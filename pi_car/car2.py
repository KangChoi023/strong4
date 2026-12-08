# ==========================================
# car_merged.py  - 파이카 주행 통합본
# ==========================================
#  기반 : car_control_mqtt.py (상태 머신 + 후진 + MQTT 관제)
#  추가 : car1.py 의 조향 점진적 하강(감쇠)
#
#  계보 : car.py -> car_1.py (후진 추가) -> car_control_mqtt.py (관제 추가)
#                              \-> car1.py (조향 감쇠 추가)
#  car_previous / car_before_final / car_backup 은 이전 구조(좌우 2값 제어)라 합치지 않음
#
#  2026-12-03 추가
#    - 배터리 전압별 출력 (3-2. 참고): 7.5V 이하면 LOW 출력, 넘으면 기존(HIGH) 출력
#    (키 배치는 원래대로: w 전진 / x 후진 / a 좌 / d 우 / s 정지 / q 종료)
#    - 출발 보정: 정지 상태에서 출발할 때 0.15초 동안 출력을 올렸다가 원래대로 (1. 참고)
#  [2026-12-03] 로그 파일 기능 추가 (맨 아래 '로그 파일' 부분)
#    터미널에 찍히는 내용(0.1초 상태 줄 포함)을 그대로 logs/ 폴더에 저장 + 누른 키 + 에러
#    시작할 때 배터리 전압을 1초 동안 재서 기록 (기록용, 주행 출력에는 영향 없음)
# ==========================================

import sys
import time
import select
import termios
import tty
import traceback
import queue
import json

try:
    import paho.mqtt.client as mqtt
except ImportError:
    mqtt = None
# MQTT 라이브러리 (pip install "paho-mqtt>=2.0"). 없으면 ControlLink 생성 시 안내 후 종료

from motor import Ordinary_Car
from infrared import Infrared

# ==========================================
# 0. 상태 머신 정의
# ==========================================
#
#  [라인트레이싱 상태] - 매 주기 센서값(IR)으로 결정
#
#    IR == 2       -> DRIVE : 정상 직진 (4바퀴 동일 출력)
#    IR == 7       -> 교차로 시퀀스 진입 (정지)
#    그 외 전부    -> STEER : 뒷바퀴 출력 유지 + 앞바퀴 좌우 차등으로 조향
#                    (1, 3, 4, 5, 6, 0)
#
#  [교차로 시퀀스] - 시간 / 키 입력으로 진행
#
#    J_VERIFY -> J_APPROACH -> J_HOLD --(w)--> J_EXIT
#                                     --(a/d)-> J_TURN -> J_SETTLE -> J_EXIT
#                                     --(x)--> R_EXIT -> R_DRIVE / R_STEER
#    J_EXIT 에서 라인을 다시 잡으면 DRIVE / STEER 로 복귀
#
#  [후진 라인트레이싱] - x 키로 시작 (정지 상태 / 교차로 대기 상태)
#
#    IR == 2       -> R_DRIVE : 후진 직진
#    IR == 7       -> 교차로 시퀀스 진입 (전진과 같은 J_VERIFY -> J_APPROACH -> J_HOLD)
#                     후진으로 도착해도 전진으로 도착했을 때와 같은 위치에 멈춤
#    그 외         -> R_STEER : 차 앞부분(센서)이 라인 쪽으로 오도록 좌우 차등 후진
#    IR == 0 이 REVERSE_LOST_STOP_TIME 이상 -> 자동 정지 (후진은 탐색하지 않음)
#
#    ※ 센서가 차 앞쪽에 있어서 후진할 때는 센서가 '꼬리' 쪽이 됨.
#      센서는 라인 위에 붙어 있어도 진행 방향(차 뒤쪽)은 조금씩 틀어질 수 있으므로
#      후진은 느리게, 교차로 한두 구간 정도의 짧은 거리에 쓰는 것을 권장.
#
#  [교차로 대기(J_HOLD) 키] - 전진 / 후진으로 도착한 경우 모두 동일
#    w = 전진 직진 / x = 후진 직진 / a = 좌회전 / d = 우회전
#
#  [관제 경로] - MQTT 로 수신 (3-3. 관제 통신 설정 참고)
#    메시지 1개 = 경로 1개 (start_cmd + nodes/commands 리스트)
#    S = 직진 / L = 좌회전 / R = 우회전 / P = 정지 / B = 후진
#    키보드 조작도 그대로 사용 가능 (수동 테스트용)
#
#  STOP : 정지 (시작 대기 / s 키)
#
#  센서 비트 (REVERSE_SENSOR 보정 후)
#    4 = 왼쪽(100), 2 = 가운데(010), 1 = 오른쪽(001)

ST_STOP = "STOP"
ST_DRIVE = "DRIVE"
ST_STEER = "STEER"
ST_J_VERIFY = "J_VERIFY"
ST_J_APPROACH = "J_APPROACH"
ST_J_HOLD = "J_HOLD"
ST_J_TURN = "J_TURN"
ST_J_SETTLE = "J_SETTLE"
ST_J_EXIT = "J_EXIT"
ST_R_DRIVE = "R_DRIVE"
ST_R_STEER = "R_STEER"
ST_R_EXIT = "R_EXIT"

FOLLOW_STATES = (ST_DRIVE, ST_STEER)
REVERSE_STATES = (ST_R_DRIVE, ST_R_STEER)

MOVING_STATES = (
    ST_DRIVE,
    ST_STEER,
    ST_R_DRIVE,
    ST_R_STEER,
    ST_J_VERIFY,
    ST_J_APPROACH,
    ST_J_TURN,
    ST_J_SETTLE,
    ST_J_EXIT,
    ST_R_EXIT,
)
# 관제에 MOVING 으로 보고할 상태. 교차로 확인(0.08초)·안정화(0.1초)의 짧은 정지도
# 교차로 통과 과정이므로 MOVING. J_HOLD(할 일 없이 대기)와 STOP 은 STOP

# 센서값 분류 결과
EV_DRIVE = "DRIVE"
EV_JUNCTION = "JUNCTION"
EV_STEER = "STEER"

# 조향 단계
LV_NONE = "NONE"  # 조향 없음 (직진)
LV_SOFT = "SOFT"  # 약한 조향 (IR 6 / 3)
LV_HARD = "HARD"  # 강한 조향 (IR 4 / 1)
LV_SEARCH = "SEARCH"  # 라인 놓침 (IR 0) 탐색


# ==========================================
# 1. 주행 출력 설정
# ==========================================

# DRIVE (IR=2): 4바퀴 동일
FORWARD_SPEED = 450

# STEER 프로파일: (앞-안쪽, 앞-바깥쪽, 뒤-안쪽, 뒤-바깥쪽)
#   좌회전 -> 안쪽 = 왼쪽 바퀴, 바깥쪽 = 오른쪽 바퀴
#   우회전 -> 반대
#
#   [헛돌기 대책]
#   - 바깥쪽 뒷바퀴도 같이 밀어준다 (좌회전이면 오른쪽 뒷바퀴 가속)
#     -> 회전력이 앞바퀴 한 개에 몰리지 않고 바깥쪽 앞/뒤 두 바퀴로 분산
#   - 안쪽 앞바퀴는 역회전 대신 저속 정회전
#     -> 역회전은 차를 그 자리에 세우는 힘이 커서 바닥에서 쉽게 헛돔
#   - 바깥쪽 앞바퀴 최대값을 낮춤 (한 바퀴에 큰 토크 = 미끄러짐)
STEER_PROFILE = {
    #            앞in  앞out  뒤in  뒤out
    LV_SOFT: (150, 750, 150, 650),
    LV_HARD: (-100, 950, 0, 850),
    LV_SEARCH: (-500, 1000, 0, 900),
}

# 조향 중 뒷바퀴 최소 출력 (조향 중 뒷바퀴는 절대 정지/역회전하지 않음)
REAR_MIN_SPEED = 0

# 앞-안쪽 바퀴 최소 출력
#   0  = 역회전 금지 (권장, 헛돌기 방지)
#   음수 = 역회전 허용 (바닥 마찰이 좋아 더 급하게 꺾어야 할 때만)
FRONT_INNER_MIN = -500

# 라인 놓침(IR=0) + 마지막 방향이 중앙일 때 직진 탐색 속도
SEARCH_FORWARD_SPEED = 350

# IR 값 -> (방향, 조향 단계)   방향: -1 왼쪽 / 1 오른쪽
STEER_TABLE = {
    4: (-1, LV_HARD),
    6: (-1, LV_SOFT),
    1: (1, LV_HARD),
    3: (1, LV_SOFT),
}

# ------------------------------------------
# 정체(헛돌기) 탈출 킥
# ------------------------------------------
# 엔코더가 없으므로 "같은 조향 센서값이 오래 안 바뀜" = 차가 멈춘 것으로 추정.
# 감지되면 짧게 4바퀴 모두 정회전으로 밀어 정지마찰을 끊고 다시 조향.
KICK_ENABLE = True
STALL_DETECT_TIME = 0.50  # 같은 값이 이 시간 이상 지속되면 정체로 판단
KICK_TIME = 0.10  # 킥 지속 시간
KICK_COOLDOWN = 0.40  # 킥 후 재감지 대기
#            앞in  앞out  뒤in  뒤out
KICK_PROFILE = (450, 850, 450, 850)

# ------------------------------------------
# 출발 보정 (정지 상태에서 출발할 때 잠깐 세게)
# ------------------------------------------
# 멈춰 있을 때는 정지마찰 때문에 평소 출력(450)으로는 바퀴가 안 돌 때가 있음.
# (위의 킥은 조향 중에만 동작해서 직선 위(IR=2)에서 출발할 때는 도와주지 못함)
#
# 출발하는 순간 START_BOOST_TIME 동안, 가장 센 바퀴가 START_BOOST_SPEED 가 되도록
# 4바퀴를 같은 비율로 키움 (조향 방향은 그대로 유지).
# 시간이 끝나면 출력 변화량 제한(SLEW)에 따라 1~2주기 만에 원래 출력으로 내려옴.
#
#   적용   : 정지(STOP)에서 w / x 출발, 교차로 대기에서 w / x 출발, 회전 후 탈출,
#            관제 명령으로 정지 상태에서 출발
#   적용 안 함 : 교차로 진입 위치 맞춤(J_APPROACH) - 시간으로 거리를 맞추는 동작이라
#                세게 밀면 교차로 중심을 지나쳐 버림
#                교차로 회전 - 이미 출력이 충분히 큼
#
#   그래도 가끔 안 움직이면 : START_BOOST_SPEED 를 올림
#   출발할 때 튀어 나가면   : START_BOOST_TIME 을 줄이거나 START_BOOST_SPEED 를 낮춤
START_BOOST_ENABLE = True
START_BOOST_SPEED = 800  # 출발 순간 가장 센 바퀴 출력
START_BOOST_TIME = 0.15  # 출발 보정 시간 (초)

# 출력 상한 (세트장 크기 고려)
FOLLOW_MAX_SPEED = 1000

# 출력 변화량 제한 (주기당)
#   너무 크면 출력이 급변하면서 바퀴가 헛돌기 쉬움
FRONT_SLEW_STEP = 400
REAR_SLEW_STEP = 300

# ------------------------------------------
# 조향 점진적 하강 (감쇠)  <- car1.py
# ------------------------------------------
# 조향을 시작한 순간에는 STEER_PROFILE 출력 그대로 꺾고,
# 같은 조향이 이어지는 동안 조향 세기를 점점 줄여서
# 너무 많이 돌아 라인을 반대쪽으로 넘어가는 것을 막는다.
#
#   세기(gain) 1.0 = STEER_PROFILE 그대로
#   세기 0.0       = 직진(FORWARD_SPEED)과 같음
#   실제 출력 = 직진 + (프로파일 - 직진) x 세기
#
#   - 6/3 -> 4/1 처럼 더 많이 벗어나거나 반대쪽으로 넘어가면 1.0 부터 다시 시작
#   - 4/1 -> 6/3 처럼 라인 쪽으로 돌아오는 중이면 줄어들던 세기를 그대로 이어감
#   - 직진(IR=2)으로 돌아오면 초기화
#   - SEARCH(라인 놓침)는 줄이지 않음 (라인을 다시 찾아야 하므로)
#   - 라인을 놓쳤다가 다시 잡으면 1.0 부터 다시 (통합하면서 추가)
#
#   여전히 확 꺾이면  : STEER_DECAY_TIME 을 줄이거나 STEER_DECAY_FLOOR 를 낮춤
#   커브를 못 따라가면 : STEER_DECAY_TIME 을 늘리거나 STEER_DECAY_FLOOR 를 높임
#   감쇠 없이 예전처럼 : STEER_DECAY_ENABLE = False  (car_control_mqtt.py 와 같은 주행)
STEER_DECAY_ENABLE = True
STEER_DECAY_TIME = 0.30  # 세기 1.0 에서 바닥값까지 줄어드는 시간 (초)
STEER_DECAY_FLOOR = 0.40  # 바닥값 (조향 성분을 최소 40% 는 유지)
STEER_DECAY_LEVELS = (LV_SOFT, LV_HARD)

# 조향 단계 크기 비교용 (클수록 라인에서 많이 벗어난 상태)
STEER_LEVEL_RANK = {LV_NONE: 0, LV_SOFT: 1, LV_HARD: 2, LV_SEARCH: 3}

# 짧은 IR=0 공백에서는 이전 출력 유지
LINE_GAP_HOLD_TIME = 0.12

SENSOR_INTERVAL = 0.02
PRINT_INTERVAL = 0.10

REVERSE_SENSOR = True


# ==========================================
# 2. 교차로 설정
# ==========================================

JUNCTION_CONFIRM_TIME = 0.08
JUNCTION_REARM_TIME = 0.30

JUNCTION_APPROACH_SPEED = 450
JUNCTION_APPROACH_TIME = 0.3
# (car.py / car1.py 는 0.35)

JUNCTION_TURN_SPEED = 1520
# (car_1.py 1480 / car.py, car1.py 1800)
JUNCTION_TURN_FORWARD_BIAS = 125

LEFT_90_TIME = 0.70
RIGHT_90_TIME = 0.65
# (car.py / car1.py 는 둘 다 0.75)

TURN_SETTLE_TIME = 0.10

STRAIGHT_EXIT_TIME = 0.30

TURN_EXIT_TIME = 0.30
TURN_EXIT_SPEED = 450


# ==========================================
# 3. 교차로 탈출
# ==========================================

EXIT_MIN_FORWARD_TIME = 0.12
EXIT_LINE_CONFIRM_TIME = 0.04

EXIT_EXTRA_SEARCH_TIME = 0.15
EXIT_SEARCH_SPEED = 300


# ==========================================
# 3-1. 후진 설정
# ==========================================

# 후진 직진 (IR=2) 출력 크기 (실제 출력은 음수)
#   후진은 센서가 꼬리 쪽이라 불안정 -> 전진보다 느리게
#   너무 낮아서 차가 안 움직이면 올릴 것
REVERSE_SPEED = 400

# 후진 조향 프로파일 (출력 크기, 실제 출력은 음수)
#   (앞-라인쪽, 앞-반대쪽, 뒤-라인쪽, 뒤-반대쪽)
#   라인쪽 = 센서에 라인이 보이는 쪽 (IR 4/6 -> 왼쪽, IR 1/3 -> 오른쪽)
#
#   후진 중 차 앞부분(센서)을 라인 쪽으로 돌리려면
#   '라인쪽' 바퀴를 더 빠르게 후진시켜야 함 (전진 조향과 세게 도는 쪽이 반대)
#     예) 라인이 왼쪽(IR=4): 왼쪽 -650 / 오른쪽 -150
#         -> 차가 반시계로 돌면서 앞부분이 왼쪽(라인 쪽)으로 이동
#   후진은 세게 꺾을수록 차 뒤쪽이 크게 휘므로 전진보다 약하게 시작
REVERSE_STEER_PROFILE = {
    #           앞line 앞opp  뒤line 뒤opp
    LV_SOFT: (500, 300, 500, 300),  # IR 6 / 3
    LV_HARD: (650, 150, 650, 150),  # IR 4 / 1
}

# 후진 중 라인 놓침(IR=0)
#   이 시간까지는 직전 출력 유지, 넘으면 자동 정지 (후진은 탐색하지 않음)
REVERSE_LOST_STOP_TIME = 0.40

# 후진으로 교차로 감지 후 위치 맞춤
#   센서(차 앞쪽)가 교차로를 볼 때 차 중심은 이미 교차로를 지나 있음
#   -> 정지 후 '전진'으로 이만큼 되돌아와서, 전진으로 도착했을 때와 같은 위치에 멈춤
#   후진 관성으로 더 밀려나 회전 후 라인이 어긋나면 조금 늘릴 것
#   0 으로 두면 센서가 교차로를 본 자리에서 바로 멈춤
REVERSE_JUNCTION_APPROACH_TIME = 0.35

# 교차로 대기에서 x (후진 직진 통과)
#   센서가 차 앞쪽이라 교차로 가로선을 센서가 지나가야 뒤쪽 라인을 볼 수 있음
#   가로선(7)을 지나기 전이면서 이 시간 전에 보이는 라인은 앞쪽 라인이므로 무시
REVERSE_EXIT_MIN_TIME = 0.45
# 이 시간 안에 뒤쪽 라인을 못 찾으면 정지
REVERSE_EXIT_MAX_TIME = 1.50


# ==========================================
# 3-2. 배터리 전압별 출력
# ==========================================
#
#  모터 출력은 PWM 비율이라 배터리 전압이 내려가면 같은 값이어도 힘이 약해짐.
#  (특히 교차로 회전은 시간 기준이라 배터리가 낮으면 90도보다 덜 돎)
#  -> 시작할 때 배터리 전압을 재서 출력 세트를 고른다.
#
#    전압 > BATTERY_LOW_VOLTAGE  : HIGH = 위 1~3-1 에 적힌 값 그대로
#    전압 <= BATTERY_LOW_VOLTAGE : LOW  = 아래 POWER_PROFILE_LOW 값으로 바꿔서 사용
#
#  - 모터가 멈춘 정지(STOP) 상태에서만 잰다 (달리는 중에는 전압이 처져서 부정확)
#    프로그램 시작 시 1번 + 정지 상태에서 BATTERY_RECHECK_INTERVAL 마다 다시 잼
#  - 달리는 중에는 출력 세트를 절대 바꾸지 않음
#  - 한 번 LOW 가 되면 프로그램을 끝낼 때까지 LOW 유지
#    (배터리는 쓰는 중에 다시 올라가지 않으므로, 7.5V 근처에서 왔다갔다 하는 것 방지)
#  - 전압을 못 읽으면 HIGH 로 주행하고 경고만 출력

BATTERY_CHECK_ENABLE = True
# False 로 두면 전압을 재지 않고 항상 HIGH 출력

BATTERY_LOW_VOLTAGE = 7.5
# 이 값 이하이면 LOW 출력

BATTERY_PCB_VERSION = 2
# 확장 보드 버전 (params.json 의 Pcb_Version 과 같게). 전압 환산 계수가 달라짐
#   1 -> 측정값 x 3.3V 기준 x 3 / 2 -> 측정값 x 5.2V 기준 x 2  (Freenove adc.py / test.py 와 같은 계산)

BATTERY_SAMPLES = 5
# 몇 번 읽어서 평균 낼지

BATTERY_RECHECK_INTERVAL = 2.0
# 정지 상태에서 다시 재는 주기 (초)

# LOW 출력 세트 (7.5V 이하)
#   처음 값은 HIGH 의 약 1.1배 (8.0V -> 7.3V 로 떨어진 만큼 보정).
#   시간 값(90도 회전 시간 등)은 그대로 두고 속도로 보정함.
#   트랙에서 돌려 보고 맞춰서 수정할 것. 여기 없는 설정은 LOW 에서도 HIGH 와 같음.
POWER_PROFILE_LOW = {
    "FORWARD_SPEED": 500,  # HIGH 450
    "SEARCH_FORWARD_SPEED": 390,  # HIGH 350
    "STEER_PROFILE": {
        #            앞in  앞out  뒤in  뒤out
        LV_SOFT: (170, 830, 170, 720),  # HIGH (150, 750, 150, 650)
        LV_HARD: (-110, 1050, 0, 940),  # HIGH (-100, 950, 0, 850)
        LV_SEARCH: (-500, 1100, 0, 990),  # HIGH (-500, 1000, 0, 900)
    },
    "KICK_PROFILE": (500, 940, 500, 940),  # HIGH (450, 850, 450, 850)
    "START_BOOST_SPEED": 880,  # HIGH 800
    "FOLLOW_MAX_SPEED": 1100,  # HIGH 1000 (LOW 조향값이 잘리지 않게 같이 올림)
    "JUNCTION_APPROACH_SPEED": 500,  # HIGH 450
    "JUNCTION_TURN_SPEED": 1650,  # HIGH 1500
    "JUNCTION_TURN_FORWARD_BIAS": 170,  # HIGH 150
    "TURN_EXIT_SPEED": 500,  # HIGH 450
    "EXIT_SEARCH_SPEED": 330,  # HIGH 300
    "REVERSE_SPEED": 440,  # HIGH 400
    "REVERSE_STEER_PROFILE": {
        #           앞line 앞opp  뒤line 뒤opp
        LV_SOFT: (550, 330, 550, 330),  # HIGH (500, 300, 500, 300)
        LV_HARD: (720, 170, 720, 170),  # HIGH (650, 150, 650, 150)
    },
}

POWER_PROFILE_HIGH = {name: globals()[name] for name in POWER_PROFILE_LOW}
# HIGH = 위에 적힌 값 그대로 (자동으로 복사. 직접 고칠 필요 없음)


# ==========================================
# 3-3. 관제 통신 설정 (MQTT)
# ==========================================
#
#  차와 관제는 서로 직접 연결하지 않고, 둘 다 브로커(Mosquitto)에 접속한다.
#  차가 알아야 하는 주소는 브로커 주소 하나뿐.
#
#  관제 -> 차   agv/<ID>/cmd     (QoS 1) 경로 1개
#    {"path_id": 5, "base_seq": 3, "start_cmd": "B",
#     "nodes": ["N2", "N3", "N7", "N8", "N12"],
#     "commands": ["L", "R", "L", "R", "P"], "ts": 1764652800.1}
#
#  차 -> 관제   agv/<ID>/status  (QoS 0) 0.5초마다 + MOVING/STOP 이 바뀌는 순간
#    {"state": "MOVING", "path_id": 5, "seq": 4, "index": 1, "ts": ...}
#
#  차 -> 관제   agv/<ID>/event   (QoS 1) 일이 생길 때 1번
#    CMD_ACCEPTED / CMD_REJECTED / NODE_PASSED / HOLD / STOPPED
#
#  차 -> 관제   agv/<ID>/online  (QoS 1, retained) "online" / "offline"(LWT)
#
#  규칙 (MQTT 통신 프로토콜 명세 작업본 기준)
#    R1 start_cmd 는 받은 즉시 실행
#    R2 nodes[0] 은 받은 뒤 처음 도착하는 교차로. 새 경로를 받으면 인덱스 0부터
#    R3 섹터(교차로 사이)에서는 S/B/P 만 허용. L/R 이 오면 거부
#    R4 회전/탈출 중에 받으면 그 동작이 끝난 뒤 적용 (P 는 즉시)
#    통신이 끊겨도 차는 세우지 않고 받은 리스트대로 계속 주행

NET_ENABLE = False
# False 로 두면 통신 없이 키보드만으로 주행 테스트

MQTT_BROKER_IP = "192.168.20.36"
# 브로커(Mosquitto)가 돌고 있는 기기의 IP (관제 Pi 예정)

MQTT_PORT = 1883
# MQTT 기본 포트

MQTT_KEEPALIVE = 5
# 이 시간(초) 동안 주고받은 게 없으면 브로커와 생존 확인.
# 차가 갑자기 꺼지면 약 1.5배(7~8초) 뒤 브로커가 offline 을 대신 발행

AGV_ID = "01"
# 차량 번호. 토픽 이름에 들어감

TOPIC_CMD = f"agv/{AGV_ID}/cmd"
TOPIC_STATUS = f"agv/{AGV_ID}/status"
TOPIC_EVENT = f"agv/{AGV_ID}/event"
TOPIC_ONLINE = f"agv/{AGV_ID}/online"

HEARTBEAT_INTERVAL = 0.5
# 상태(MOVING/STOP) 보고 주기 (초)

CMD_STRAIGHT = "S"
CMD_LEFT = "L"
CMD_RIGHT = "R"
CMD_STOP = "P"
CMD_BACK = "B"

NET_COMMANDS = (CMD_STRAIGHT, CMD_LEFT, CMD_RIGHT, CMD_STOP, CMD_BACK)


# ==========================================
# 4. 보조 함수
# ==========================================


def correct_ir(value):

    if not REVERSE_SENSOR:
        return value

    return ((value & 1) << 2) | (value & 2) | ((value & 4) >> 2)


def classify_ir(value):
    """센서값을 세 가지 상황으로 분류"""

    if value == 2:
        return EV_DRIVE

    if value == 7:
        return EV_JUNCTION

    return EV_STEER


def clamp(value, low, high):
    return max(low, min(high, value))


def limit(value):
    return clamp(value, -FOLLOW_MAX_SPEED, FOLLOW_MAX_SPEED)


def step_towards(current, target, step):

    if current < target:
        return min(current + step, target)

    if current > target:
        return max(current - step, target)

    return current


def direction_from_ir(value):

    if value in (4, 6):
        return -1

    if value in (1, 3):
        return 1

    if value == 2:
        return 0

    return None


def apply_power_profile(name):
    """출력 세트 적용 (모듈 설정값을 통째로 바꿈. 각 함수는 실행할 때 설정값을 읽음)"""

    profile = POWER_PROFILE_LOW if name == "LOW" else POWER_PROFILE_HIGH
    globals().update(profile)


class BatteryMonitor:
    """
    확장 보드 ADC(ADS7830, I2C 0x48) 2번 채널로 배터리 전압 측정.
    Freenove adc.py 와 같은 계산이지만 params.json 을 읽지 않음
    (adc.py 는 params.json 이 실행 위치에 없으면 키보드 입력을 기다리며 멈춤)
    """

    I2C_ADDRESS = 0x48
    CHANNEL = 2

    def __init__(self):

        import smbus

        self.bus = smbus.SMBus(1)

        if BATTERY_PCB_VERSION == 1:
            self.scale = 3.3 / 255.0 * 3
        else:
            self.scale = 5.2 / 255.0 * 2

        ch = self.CHANNEL
        self.command = 0x84 | ((((ch << 2) | (ch >> 1)) & 0x07) << 4)

    def _read_once(self):

        self.bus.write_byte(self.I2C_ADDRESS, self.command)

        # 같은 값이 두 번 연속 나올 때까지 (최대 10번)
        last = self.bus.read_byte(self.I2C_ADDRESS)

        for _ in range(10):

            value = self.bus.read_byte(self.I2C_ADDRESS)

            if value == last:
                return value * self.scale

            last = value

        return last * self.scale

    def read_voltage(self):

        total = 0.0

        for _ in range(BATTERY_SAMPLES):
            total += self._read_once()
            time.sleep(0.005)

        return round(total / BATTERY_SAMPLES, 2)

    def close(self):

        try:
            self.bus.close()
        except Exception:
            pass


# ==========================================
# 4-1. 관제 메시지 파싱
# ==========================================


def _is_int(value):
    return type(value) is int
    # bool(True/False) 은 파이썬에서 int 취급이라 type 으로 정확히 비교


def parse_path(text):
    """
    관제 경로 메시지(JSON) 하나를 검사해서 꺼낸다.
    반환: (경로 dict, None) / 형식이 틀리면 (None, 거부 이유)
    정해진 형식이 아니면 절대 실행하지 않는다 (잘못 해석해서 움직이는 것 방지).
    """

    try:
        data = json.loads(text)
    except ValueError:
        return None, "NOT_JSON"

    if not isinstance(data, dict):
        return None, "NOT_OBJECT"

    path_id = data.get("path_id")
    base_seq = data.get("base_seq")
    start_cmd = data.get("start_cmd")
    nodes = data.get("nodes")
    commands = data.get("commands")

    if not _is_int(path_id):
        return None, "BAD_PATH_ID"

    if not _is_int(base_seq):
        return None, "BAD_BASE_SEQ"

    if not isinstance(start_cmd, str) or start_cmd.upper() not in NET_COMMANDS:
        return None, "BAD_START_CMD"

    if not isinstance(nodes, list) or not isinstance(commands, list):
        return None, "BAD_LISTS"

    if len(nodes) != len(commands):
        return None, "LENGTH_MISMATCH"
        # 같은 인덱스끼리 짝이므로 길이가 다르면 어느 교차로 명령인지 알 수 없음

    if not all(isinstance(n, str) for n in nodes):
        return None, "BAD_NODES"

    if not all(isinstance(c, str) and c.upper() in NET_COMMANDS for c in commands):
        return None, "BAD_COMMANDS"

    return {
        "path_id": path_id,
        "base_seq": base_seq,
        "start_cmd": start_cmd.upper(),
        "nodes": list(nodes),
        "commands": [c.upper() for c in commands],
    }, None


# ==========================================
# 4-2. 관제 통신 (MQTT, 별도 스레드)
# ==========================================


class ControlLink:
    """
    브로커(Mosquitto)와 MQTT 통신.
    paho 가 내부 스레드에서 메시지를 받으면 큐에 넣기만 하고,
    메인 루프가 매 주기 꺼내서 처리한다.
    (모터 제어는 항상 메인 루프에서만 -> 스레드 충돌 없음, 기존 구조 그대로)
    """

    def __init__(self):

        if mqtt is None or not hasattr(mqtt, "CallbackAPIVersion"):
            raise RuntimeError(
                'paho-mqtt 2.x 가 필요합니다: pip install "paho-mqtt>=2.0"'
            )

        self.messages = queue.Queue()
        # 관제에서 온 경로 메시지 원문

        self.status = queue.Queue()
        # 연결 상태 변화 (CONNECTED / DISCONNECTED)

        self.client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=f"agv{AGV_ID}-car",
        )

        self.client.will_set(TOPIC_ONLINE, "offline", qos=1, retain=True)
        # 차가 비정상으로 끊기면 브로커가 대신 "offline" 을 발행 (LWT)

        self.client.reconnect_delay_set(min_delay=1, max_delay=5)
        # 끊기면 1초 ~ 5초 간격으로 자동 재접속

        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message

        self.client.connect_async(MQTT_BROKER_IP, MQTT_PORT, MQTT_KEEPALIVE)
        # 브로커가 아직 안 켜져 있어도 프로그램은 멈추지 않고 뒤에서 계속 접속 시도

        self.client.loop_start()
        # paho 통신 스레드 시작

        print(f"\n[NET] 브로커 접속 시도: {MQTT_BROKER_IP}:{MQTT_PORT}", flush=True)

    # ---------- 메인 루프에서 호출 ----------

    def poll_messages(self):
        return self._drain(self.messages)

    def poll_status(self):
        return self._drain(self.status)

    def publish(self, topic, payload, qos=0):

        payload = dict(payload)
        payload["ts"] = round(time.time(), 3)
        # 발송 시각 (로그·지연 확인용, 판단에는 사용하지 않음)

        self.client.publish(
            topic,
            json.dumps(payload, ensure_ascii=False),
            qos=qos,
        )
        # 끊긴 동안의 발행은 실패하거나 재접속 후 전송됨. 차 동작에는 영향 없음

    def close(self):

        self.client.publish(TOPIC_ONLINE, "offline", qos=1, retain=True)
        # 정상 종료도 offline 으로 알림

        self.client.disconnect()
        self.client.loop_stop()

    # ---------- paho 통신 스레드에서 호출 ----------

    @staticmethod
    def _drain(q):

        items = []

        while True:
            try:
                items.append(q.get_nowait())
            except queue.Empty:
                return items

    def _on_connect(self, client, userdata, flags, reason_code, properties):

        if reason_code.is_failure:

            print(f"\n[NET] 브로커 접속 거부: {reason_code}", flush=True)
            return

        client.subscribe(TOPIC_CMD, qos=1)
        # 재접속할 때마다 다시 구독해야 함 (그래서 여기서 구독)

        client.publish(TOPIC_ONLINE, "online", qos=1, retain=True)

        print(f"\n[NET] 브로커 연결됨: {MQTT_BROKER_IP}", flush=True)

        self.status.put("CONNECTED")

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):

        print(f"\n[NET] 브로커 연결 끊김 ({reason_code}) - 주행은 계속", flush=True)

        self.status.put("DISCONNECTED")

    def _on_message(self, client, userdata, msg):

        self.messages.put(msg.payload.decode("utf-8", errors="replace"))
        # 해석·실행은 메인 루프에서. 여기서는 큐에 넣기만


# ==========================================
# 5. 차량 클래스
# ==========================================


class Car:

    def __init__(self):

        self.motor = Ordinary_Car()
        self.infrared = Infrared()

        self.state = ST_STOP
        self.action = "INITIAL_STOP"

        self.raw = 0
        self.ir = 0

        # (앞왼, 앞오, 뒤왼, 뒤오)
        self.last_motor = None  # 실제로 보낸 출력
        self.last_request = None  # 출발 보정 전 출력

        # 현재 조향 정보
        #   line_dir: -1 왼쪽 / 0 중앙 / 1 오른쪽
        self.line_dir = 0
        self.steer_level = LV_NONE

        # 조향 점진적 하강
        self.steer_gain = 1.0  # 현재 조향 세기 (1.0 = 프로파일 그대로)
        self.steer_gain_dir = 0  # 세기를 계산하던 조향 방향
        self.steer_gain_level = LV_NONE  # 세기를 계산하던 조향 단계
        self.steer_gain_time = 0.0  # 마지막 갱신 시각

        self.line_lost_since = None

        # 정체(헛돌기) 감지 / 킥
        self.stall_value = None
        self.stall_since = 0.0
        self.kick_until = None
        self.kick_cooldown_until = 0.0

        # 교차로
        self.junction_armed = True
        self.junction_since = None
        self.rearm_since = None

        self.approach_started = 0.0
        self.approach_duration = 0.0

        # 후진
        self.junction_reverse = False  # 후진 중에 교차로를 만났는지
        self.r_exit_crossed = False  # 후진 통과 중 센서가 교차로 가로선을 지났는지

        # 관제 경로
        self.link = None
        # ControlLink (main 에서 연결)

        self.path_id = None
        # 지금 실행 중인 경로 번호

        self.plan_nodes = []
        self.plan_cmds = []
        # 관제가 준 교차로 순서 / 각 교차로에서 할 행동 (같은 인덱스끼리 짝)

        self.plan_index = 0
        # 다음에 도착할 교차로가 리스트의 몇 번째인지

        self.seq = 0
        # 출발 후 도착한 교차로 총 개수 (경로가 바뀌어도 초기화하지 않음)

        self.deferred_cmd = None
        # 회전/탈출 중에 받아서 동작이 끝난 뒤 실행할 start_cmd (R4)

        self.stopped_at_junction = False
        # 마지막 정지가 교차로 위였는지 (R3 판단용)

        self.estop_active = False
        # 비상정지 중인지. 비상정지 담당 코드가 붙으면 그 값으로 갱신

        self.last_report = None
        self.last_report_time = -1e9
        # 마지막으로 보낸 상태(MOVING/STOP)와 시각 (하트비트용)

        # 회전
        self.turn_started = 0.0
        self.turn_duration = 0.0
        self.settle_started = 0.0

        # 교차로 탈출
        self.exit_started = 0.0
        self.exit_duration = 0.0
        self.exit_speed = 0

        self.exit_after_turn = False
        self.exit_line_since = None
        self.exit_last_direction = None

        self.last_print = 0.0

        # 배터리 / 출력 세트
        self.battery = None  # BatteryMonitor (main 에서 연결)
        self.battery_v = None  # 마지막으로 잰 전압
        self.power_profile = "HIGH"  # 지금 쓰는 출력 세트
        self.battery_checked = -1e9  # 마지막으로 잰 시각

        # 출발 보정
        self.boost_until = None  # 이 시각까지 출력을 올림 (None = 보정 없음)

        self.stop_motor()

    # ======================================
    # 6. 상태 전이
    # ======================================

    def set_state(self, new_state):

        if new_state == self.state:
            return

        print(f"\n[STATE] {self.state} -> {new_state}", flush=True)

        self.state = new_state

    # ======================================
    # 7. 모터 출력
    # ======================================
    #
    # Freenove Ordinary_Car.set_motor_model(d1, d2, d3, d4)
    #   d1 = 왼쪽 앞, d2 = 왼쪽 뒤, d3 = 오른쪽 앞, d4 = 오른쪽 뒤

    def move(self, front_left, front_right, rear_left, rear_right):

        command = (
            int(round(front_left)),
            int(round(front_right)),
            int(round(rear_left)),
            int(round(rear_right)),
        )

        self.last_request = command
        # 보정 전 출력. 변화량 제한(drive_wheels)은 이 값을 기준으로 계산
        # (보정으로 키운 값이 다음 주기 계산에 섞이지 않게)

        # 출발 보정 중이면 4바퀴를 같은 비율로 키움 (정지 명령이 오면 보정 끝)
        if self.boost_until is not None:

            if time.monotonic() < self.boost_until and any(command):
                command = self.boost_command(command)
            else:
                self.boost_until = None

        if command == self.last_motor:
            return

        fl, fr, rl, rr = command

        self.motor.set_motor_model(fl, rl, fr, rr)

        self.last_motor = command

    def start_boost(self):
        """정지 상태에서 출발하기 직전에 호출 -> START_BOOST_TIME 동안 출력 올림"""

        if START_BOOST_ENABLE:
            self.boost_until = time.monotonic() + START_BOOST_TIME

    @staticmethod
    def boost_command(command):
        """가장 센 바퀴가 START_BOOST_SPEED 가 되도록 같은 비율로 키움 (이미 크면 그대로)"""

        peak = max(abs(v) for v in command)

        if peak == 0 or peak >= START_BOOST_SPEED:
            return command

        k = START_BOOST_SPEED / peak

        return tuple(int(round(v * k)) for v in command)

    def move_sides(self, left, right):
        """좌/우 측면 단위 출력 (교차로 회전, 탈출용)"""

        self.move(left, right, left, right)

    def stop_motor(self):

        self.move(0, 0, 0, 0)

    def drive_wheels(
        self, front_left, front_right, rear_left, rear_right, rear_floor=0
    ):
        """
        라인트레이싱용 출력 (4바퀴 개별).
        앞/뒤 각각 다른 변화량 제한 적용.
        rear_floor > 0 이면 변화량 제한 중에도 뒷바퀴가 그 값 아래로 내려가지 않음.
        """

        target = (
            limit(front_left),
            limit(front_right),
            limit(rear_left),
            limit(rear_right),
        )

        old = self.last_request or (0, 0, 0, 0)

        steps = (
            FRONT_SLEW_STEP,
            FRONT_SLEW_STEP,
            REAR_SLEW_STEP,
            REAR_SLEW_STEP,
        )

        fl, fr, rl, rr = (step_towards(o, t, s) for o, t, s in zip(old, target, steps))

        if rear_floor > 0:
            rl = max(rl, rear_floor)
            rr = max(rr, rear_floor)

        self.move(fl, fr, rl, rr)

    @staticmethod
    def map_sides(direction, profile):
        """
        (앞in, 앞out, 뒤in, 뒤out) -> (앞왼, 앞오, 뒤왼, 뒤오)
        direction < 0 : 좌회전 (안쪽 = 왼쪽)
        direction > 0 : 우회전 (안쪽 = 오른쪽)
        """

        f_in, f_out, r_in, r_out = profile

        if direction < 0:
            return f_in, f_out, r_in, r_out

        return f_out, f_in, r_out, r_in

    def apply_steer(self, direction, level):
        """방향 / 조향 단계 -> 실제 바퀴 출력"""

        # 중앙 (조향 없음)
        if direction == 0 or level == LV_NONE:

            if level == LV_SEARCH:
                speed = SEARCH_FORWARD_SPEED
            else:
                speed = FORWARD_SPEED

            self.drive_wheels(speed, speed, speed, speed, rear_floor=REAR_MIN_SPEED)
            return

        f_in, f_out, r_in, r_out = STEER_PROFILE[level]

        # 점진적 하강: 직진 출력과 프로파일 사이를 조향 세기 비율로 섞음
        if STEER_DECAY_ENABLE and level in STEER_DECAY_LEVELS:

            gain = self.steer_gain
            base = FORWARD_SPEED

            f_in = base + (f_in - base) * gain
            f_out = base + (f_out - base) * gain
            r_in = base + (r_in - base) * gain
            r_out = base + (r_out - base) * gain

        # 안전 하한 적용
        f_in = max(f_in, FRONT_INNER_MIN)
        r_in = max(r_in, REAR_MIN_SPEED)
        r_out = max(r_out, REAR_MIN_SPEED)

        fl, fr, rl, rr = self.map_sides(direction, (f_in, f_out, r_in, r_out))

        self.drive_wheels(fl, fr, rl, rr, rear_floor=REAR_MIN_SPEED)

    # --------------------------------------
    # 정체(헛돌기) 탈출 킥
    # --------------------------------------

    def reset_stall(self):

        self.stall_value = None
        self.kick_until = None

    def run_kick(self, value, now):
        """
        True 반환 시 이번 주기는 킥 출력으로 처리됨.
        같은 조향 센서값이 STALL_DETECT_TIME 이상 지속되면
        차가 헛돌며 멈춘 것으로 보고 짧게 밀어준다.
        """

        if not KICK_ENABLE:
            return False

        # 킥 진행 중
        if self.kick_until is not None:

            if now < self.kick_until:
                return True

            # 킥 종료
            self.kick_until = None
            self.kick_cooldown_until = now + KICK_COOLDOWN
            self.stall_since = now
            return False

        # 센서값이 바뀌었으면 차가 움직이고 있다고 판단
        if value != self.stall_value:

            self.stall_value = value
            self.stall_since = now
            return False

        if now < self.kick_cooldown_until:
            return False

        if now - self.stall_since < STALL_DETECT_TIME:
            return False

        # 킥 시작 (변화량 제한 없이 즉시 출력)
        if self.line_dir == 0:

            speed = KICK_PROFILE[1]
            self.move(speed, speed, speed, speed)
            self.action = "KICK_FORWARD"

        else:

            self.move(*self.map_sides(self.line_dir, KICK_PROFILE))
            side = "LEFT" if self.line_dir < 0 else "RIGHT"
            self.action = f"KICK_{side}"

        self.kick_until = now + KICK_TIME

        # 차가 멈춰 있었다는 뜻이므로 줄어든 조향 세기도 1.0 부터 다시
        self.steer_gain = 1.0
        self.steer_gain_time = now

        print(f"\n[STALL -> {self.action}]", flush=True)

        return True

    # ======================================
    # 8. 전체 정지
    # ======================================

    def stop_all(self, reason="MANUAL_STOP"):

        self.stop_motor()

        if self.state != ST_STOP:
            self.stopped_at_junction = self.state == ST_J_HOLD
        # 교차로 대기 중에 멈췄는지 기록 (다음 명령이 L/R 일 때 허용 여부 판단용).
        # 이미 STOP 인데 또 불린 경우는 기존 값 유지

        self.set_state(ST_STOP)
        self.action = reason

        self.line_lost_since = None
        self.junction_since = None
        self.rearm_since = None

        self.exit_line_since = None
        self.exit_last_direction = None

        self.junction_reverse = False
        self.r_exit_crossed = False

        self.deferred_cmd = None
        # 정지해도 경로 리스트와 진행 위치는 유지 (다시 출발하면 이어서 진행).
        # 회전 후 실행하려고 보류해 둔 start_cmd 만 취소

        print("\n[STOP]", reason, flush=True)

        self.emit("STOPPED", reason=reason)

    # ======================================
    # 9. 라인트레이싱 시작
    # ======================================

    def start_follow(self, keep_direction=False):

        self.line_lost_since = None
        self.junction_since = None

        self.reset_stall()

        if not keep_direction:
            self.line_dir = 0
            self.steer_level = LV_NONE

        self.reset_steer_gain()

        self.action = "FOLLOW_START"
        self.set_state(ST_DRIVE)

    # ======================================
    # 10. 교차로 재인식
    # ======================================

    def update_rearm(self, value, now):

        if self.junction_armed:
            return

        if value in (1, 2, 3, 4, 5, 6):

            if self.rearm_since is None:

                self.rearm_since = now

            elif now - self.rearm_since >= JUNCTION_REARM_TIME:

                self.junction_armed = True
                self.rearm_since = None

                print("\n[JUNCTION READY]")

        else:

            self.rearm_since = None

    # ======================================
    # 11. 라인트레이싱 상태 머신 (DRIVE / STEER)
    # ======================================

    def follow_step(self, value, now):

        self.update_rearm(value, now)

        event = classify_ir(value)

        # ---------- IR == 7 : 교차로 ----------
        if event == EV_JUNCTION:

            if self.junction_armed:
                self.enter_junction(now)
                return

            # 방금 처리한 교차로 위 -> 직진 통과
            self.set_state(ST_DRIVE)
            self.drive_step("PASS_JUNCTION")
            return

        # ---------- IR == 2 : 정상 직진 ----------
        if event == EV_DRIVE:

            self.set_state(ST_DRIVE)
            self.drive_step("FORWARD")
            return

        # ---------- 그 외 : 조향 ----------
        self.set_state(ST_STEER)
        self.steer_step(value, now)

    # --------------------------------------
    # DRIVE
    # --------------------------------------

    def drive_step(self, action):

        if self.line_lost_since is not None:
            print("\n[LINE RECOVERED]")

        self.line_lost_since = None

        self.line_dir = 0
        self.steer_level = LV_NONE

        self.reset_stall()

        # 라인 중앙으로 돌아옴 -> 다음 조향은 세기 1.0 부터
        self.reset_steer_gain()

        self.action = action

        self.drive_wheels(FORWARD_SPEED, FORWARD_SPEED, FORWARD_SPEED, FORWARD_SPEED)

    # --------------------------------------
    # 조향 점진적 하강 (세기 계산)
    # --------------------------------------

    def reset_steer_gain(self):

        self.steer_gain = 1.0
        self.steer_gain_dir = 0
        self.steer_gain_level = LV_NONE

    def update_steer_gain(self, direction, level, now):
        """
        이번 주기의 조향 세기(self.steer_gain) 갱신.
          더 많이 벗어남 / 반대쪽으로 넘어감 -> 1.0 부터 다시
          같은 조향 유지 / 라인 쪽으로 돌아오는 중 -> 시간에 따라 계속 줄임
        """

        if not STEER_DECAY_ENABLE or level not in STEER_DECAY_LEVELS:

            self.steer_gain = 1.0

        else:

            restart = (
                direction != self.steer_gain_dir
                or STEER_LEVEL_RANK[level] > STEER_LEVEL_RANK[self.steer_gain_level]
            )

            if restart:

                self.steer_gain = 1.0

            else:

                dt = max(0.0, now - self.steer_gain_time)
                rate = (1.0 - STEER_DECAY_FLOOR) / STEER_DECAY_TIME

                self.steer_gain = max(STEER_DECAY_FLOOR, self.steer_gain - rate * dt)

        self.steer_gain_dir = direction
        self.steer_gain_level = level
        self.steer_gain_time = now

    # --------------------------------------
    # STEER (뒷바퀴 최소 출력 유지 + 앞바퀴/바깥쪽 뒷바퀴 조향)
    # --------------------------------------

    def steer_step(self, value, now):

        # 정체 감지 시 짧게 밀어주기
        if self.run_kick(value, now):
            return

        # IR=0 : 라인 놓침
        if value == 0:
            self.handle_line_lost(now)
            return

        if self.line_lost_since is not None:
            print("\n[LINE RECOVERED]")

        self.line_lost_since = None

        if value in STEER_TABLE:

            self.line_dir, self.steer_level = STEER_TABLE[value]

            side = "LEFT" if self.line_dir < 0 else "RIGHT"
            self.action = f"STEER_{self.steer_level}_{side}"

        else:

            # IR=5 (101) 등 판단 불가 -> 이전 조향 유지
            self.action = "KEEP_PREVIOUS"

        self.update_steer_gain(self.line_dir, self.steer_level, now)

        self.apply_steer(self.line_dir, self.steer_level)

    def handle_line_lost(self, now):

        if self.line_lost_since is None:

            self.line_lost_since = now
            print("\n[LINE LOST]")

        elapsed = now - self.line_lost_since

        # 1단계: 짧은 공백 -> 이전 조향 그대로
        if elapsed < LINE_GAP_HOLD_TIME:

            self.action = "GAP_HOLD"
            self.apply_steer(self.line_dir, self.steer_level)
            return

        # 2단계: 마지막 방향으로 계속 탐색 (자동 정지 없음)
        if self.line_dir < 0:
            self.action = "SEARCH_LEFT"
        elif self.line_dir > 0:
            self.action = "SEARCH_RIGHT"
        else:
            self.action = "SEARCH_FORWARD"

        self.steer_level = LV_SEARCH
        self.reset_steer_gain()
        # 탐색 중에는 세기 계산이 멈춰 있어서, 그대로 두면 라인을 다시 잡는 순간
        # 놓친 시간만큼 한꺼번에 줄어 바로 바닥값이 됨 -> 복귀하면 1.0 부터 다시

        self.apply_steer(self.line_dir, LV_SEARCH)

    # ======================================
    # 12. 교차로 진입 / 확인
    # ======================================

    def enter_junction(self, now, reverse=False):

        self.stop_motor()

        self.line_lost_since = None
        self.junction_since = now

        # 후진 중에 만난 교차로인지 기억 (위치 맞춤 / 오인식 복귀 방향에 사용)
        self.junction_reverse = reverse

        self.action = "VERIFY_JUNCTION"
        self.set_state(ST_J_VERIFY)

        if reverse:
            print("\n[JUNCTION CHECK] (REVERSE)")
        else:
            print("\n[JUNCTION CHECK]")

    def verify_junction(self, value, now):

        self.stop_motor()

        if value == 7:

            if now - self.junction_since >= JUNCTION_CONFIRM_TIME:

                self.junction_armed = False
                self.rearm_since = None
                self.junction_since = None

                print("\n[JUNCTION CONFIRMED]")

                self.start_approach()

            return

        # 교차로 오인식 -> 라인트레이싱 복귀
        self.junction_since = None

        print("\n[FALSE JUNCTION]")

        # 원래 가던 방향으로 복귀
        if self.junction_reverse:
            self.start_reverse()
            self.reverse_step(value, now)
        else:
            self.start_follow()
            self.follow_step(value, now)

    # ======================================
    # 13. 교차로 진입 전진 (위치 맞춤)
    # ======================================
    #
    #  전진 도착: 센서가 교차로를 본 시점에 차 중심은 아직 교차로 앞
    #             -> 전진해서 차 중심을 교차로 위로
    #  후진 도착: 센서가 교차로를 본 시점에 차 중심은 이미 교차로를 지남
    #             -> 역시 '전진'해서 차 중심을 교차로 위로 되돌림
    #  두 경우 모두 센서가 교차로를 보는 차 위치는 같으므로 전진 거리도 같음

    def start_approach(self):

        self.set_state(ST_J_APPROACH)

        self.approach_started = time.monotonic()

        if self.junction_reverse:
            self.approach_duration = REVERSE_JUNCTION_APPROACH_TIME
            self.action = "R_JUNCTION_APPROACH"
        else:
            self.approach_duration = JUNCTION_APPROACH_TIME
            self.action = "JUNCTION_APPROACH"

        if self.approach_duration <= 0:
            return

        self.move_sides(JUNCTION_APPROACH_SPEED, JUNCTION_APPROACH_SPEED)

    def approach_step(self, now):

        if now - self.approach_started < self.approach_duration:
            return

        self.stop_motor()

        self.action = "JUNCTION_STOP"
        self.set_state(ST_J_HOLD)

        # 관제 경로 리스트에서 이 교차로의 명령을 꺼내 바로 실행
        self.on_junction_reached()

    # ======================================
    # 14. 교차로 좌우회전
    # ======================================

    def start_turn(self, direction):

        self.turn_started = time.monotonic()

        if direction == "LEFT":

            self.turn_duration = LEFT_90_TIME

            left = -JUNCTION_TURN_SPEED
            right = JUNCTION_TURN_SPEED

        else:

            self.turn_duration = RIGHT_90_TIME

            left = JUNCTION_TURN_SPEED
            right = -JUNCTION_TURN_SPEED

        left += JUNCTION_TURN_FORWARD_BIAS
        right += JUNCTION_TURN_FORWARD_BIAS

        self.action = "TURN_" + direction
        self.set_state(ST_J_TURN)

        self.move_sides(left, right)

    def turn_step(self, now):

        if now - self.turn_started < self.turn_duration:
            return

        self.stop_motor()

        self.action = "TURN_FINISHED"
        self.set_state(ST_J_SETTLE)

        self.settle_started = now

    # ======================================
    # 15. 회전 후 안정화
    # ======================================

    def settle_step(self, now):

        self.stop_motor()

        if now - self.settle_started >= TURN_SETTLE_TIME:

            self.start_exit(after_turn=True)

    # ======================================
    # 16. 교차로 탈출 시작
    # ======================================

    def start_exit(self, after_turn=False):

        self.exit_after_turn = after_turn
        self.exit_started = time.monotonic()

        if after_turn:

            self.exit_duration = TURN_EXIT_TIME
            self.exit_speed = TURN_EXIT_SPEED

            self.action = "TURN_EXIT_FORWARD"

        else:

            self.exit_duration = STRAIGHT_EXIT_TIME
            self.exit_speed = FORWARD_SPEED

            self.action = "STRAIGHT_EXIT"

        self.exit_line_since = None
        self.exit_last_direction = None

        self.set_state(ST_J_EXIT)

        # 같은 교차로 재감지 방지
        self.junction_armed = False
        self.rearm_since = None

        self.start_boost()
        self.move_sides(self.exit_speed, self.exit_speed)

    # ======================================
    # 17. 교차로 탈출 중 센서 처리
    # ======================================

    def exit_step(self, value, now):

        elapsed = now - self.exit_started

        # 교차로 내부
        if value == 7:

            self.exit_line_since = None

        # 라인 감지
        elif value in (1, 2, 3, 4, 5, 6):

            observed_direction = direction_from_ir(value)

            if observed_direction is not None:
                self.exit_last_direction = observed_direction

            if elapsed >= EXIT_MIN_FORWARD_TIME:

                if self.exit_line_since is None:

                    self.exit_line_since = now

                elif now - self.exit_line_since >= EXIT_LINE_CONFIRM_TIME:

                    self.complete_exit(value, now)
                    return

            else:

                self.exit_line_since = None

        else:

            self.exit_line_since = None

        # 기본 직진
        if elapsed < self.exit_duration:
            return

        # 추가 탐색
        if elapsed < (self.exit_duration + EXIT_EXTRA_SEARCH_TIME):

            self.move_sides(EXIT_SEARCH_SPEED, EXIT_SEARCH_SPEED)

            self.action = "EXIT_SEARCH_LINE"
            return

        # 시간 초과 -> 정지하지 않고 라인트레이싱으로 전환
        print("\n[EXIT TIMEOUT -> CONTINUOUS SEARCH]", flush=True)

        if self.exit_last_direction is not None:
            self.line_dir = self.exit_last_direction
        else:
            self.line_dir = 0

        self.steer_level = LV_SEARCH if self.line_dir != 0 else LV_NONE

        self.start_follow(keep_direction=True)
        self.follow_step(value, now)

    # ======================================
    # 18. 교차로 탈출 성공
    # ======================================

    def complete_exit(self, value, now):

        print("\n[EXIT LINE FOUND]", value)

        self.junction_armed = False
        self.rearm_since = None

        self.start_follow()
        self.follow_step(value, now)

    # ======================================
    # 18-1. 후진 라인트레이싱 (R_DRIVE / R_STEER)
    # ======================================

    def start_reverse(self):

        self.line_lost_since = None
        self.junction_since = None

        self.reset_stall()

        self.line_dir = 0
        self.steer_level = LV_NONE

        self.action = "REVERSE_START"
        self.set_state(ST_R_DRIVE)

    def apply_reverse_steer(self, direction, level):
        """
        방향 / 조향 단계 -> 후진 출력 (모두 음수)
        direction < 0 : 라인이 왼쪽  -> 왼쪽 바퀴를 더 빠르게 후진 (앞부분이 왼쪽으로)
        direction > 0 : 라인이 오른쪽 -> 오른쪽 바퀴를 더 빠르게 후진
        """

        if direction == 0 or level not in REVERSE_STEER_PROFILE:

            speed = -REVERSE_SPEED
            self.drive_wheels(speed, speed, speed, speed)
            return

        f_line, f_opp, r_line, r_opp = REVERSE_STEER_PROFILE[level]

        if direction < 0:
            fl, fr, rl, rr = -f_line, -f_opp, -r_line, -r_opp
        else:
            fl, fr, rl, rr = -f_opp, -f_line, -r_opp, -r_line

        self.drive_wheels(fl, fr, rl, rr)

    def reverse_step(self, value, now):

        self.update_rearm(value, now)

        # ---------- IR == 7 : 교차로 ----------
        if value == 7:

            if self.junction_armed:
                self.enter_junction(now, reverse=True)
                return

            # 방금 처리한 교차로 위 -> 후진 직진 통과
            self.set_state(ST_R_DRIVE)
            self.line_dir = 0
            self.steer_level = LV_NONE
            self.action = "R_PASS_JUNCTION"
            self.apply_reverse_steer(0, LV_NONE)
            return

        # ---------- IR == 0 : 라인 놓침 ----------
        if value == 0:

            if self.line_lost_since is None:
                self.line_lost_since = now
                print("\n[REVERSE LINE LOST]")

            if now - self.line_lost_since >= REVERSE_LOST_STOP_TIME:
                self.stop_all("REVERSE_LINE_LOST")
                return

            # 짧은 공백 -> 직전 출력 유지
            self.set_state(ST_R_STEER)
            self.action = "R_GAP_HOLD"
            self.apply_reverse_steer(self.line_dir, self.steer_level)
            return

        if self.line_lost_since is not None:
            print("\n[REVERSE LINE RECOVERED]")

        self.line_lost_since = None

        # ---------- IR == 2 : 후진 직진 ----------
        if value == 2:

            self.set_state(ST_R_DRIVE)
            self.line_dir = 0
            self.steer_level = LV_NONE
            self.action = "R_STRAIGHT"
            self.apply_reverse_steer(0, LV_NONE)
            return

        # ---------- 그 외 : 후진 조향 ----------
        self.set_state(ST_R_STEER)

        if value in STEER_TABLE:

            self.line_dir, self.steer_level = STEER_TABLE[value]

            side = "LEFT" if self.line_dir < 0 else "RIGHT"
            self.action = f"R_STEER_{self.steer_level}_{side}"

        else:

            # IR=5 (101) 등 판단 불가 -> 이전 조향 유지
            self.action = "R_KEEP_PREVIOUS"

        self.apply_reverse_steer(self.line_dir, self.steer_level)

    # ======================================
    # 18-2. 교차로 대기 -> 후진 직진 통과 (x)
    # ======================================

    def start_reverse_exit(self):

        self.exit_started = time.monotonic()
        self.exit_line_since = None
        self.r_exit_crossed = False

        self.line_dir = 0
        self.steer_level = LV_NONE

        # 센서가 교차로 가로선을 지나가는 동안 같은 교차로 재감지 방지
        self.junction_armed = False
        self.rearm_since = None

        self.action = "REVERSE_EXIT"
        self.set_state(ST_R_EXIT)

        self.start_boost()
        self.move_sides(-REVERSE_SPEED, -REVERSE_SPEED)

    def reverse_exit_step(self, value, now):

        elapsed = now - self.exit_started

        if value == 7:

            # 센서가 교차로 가로선 위
            self.r_exit_crossed = True
            self.exit_line_since = None

        elif value in (1, 2, 3, 4, 5, 6):

            # 가로선을 지났거나 최소 시간이 지난 뒤 보이는 라인만 '뒤쪽 라인'으로 인정
            if self.r_exit_crossed or elapsed >= REVERSE_EXIT_MIN_TIME:

                if self.exit_line_since is None:

                    self.exit_line_since = now

                elif now - self.exit_line_since >= EXIT_LINE_CONFIRM_TIME:

                    print("\n[REVERSE EXIT LINE FOUND]", value)

                    # 교차로 재무장은 라인 위를 잠시 후진한 뒤 update_rearm 이 처리
                    self.start_reverse()
                    self.reverse_step(value, now)
                    return

        else:

            self.exit_line_since = None

        if elapsed >= REVERSE_EXIT_MAX_TIME:
            self.stop_all("REVERSE_EXIT_NO_LINE")

    # ======================================
    # 18-3. 관제 경로 처리
    # ======================================
    #
    #  start_cmd 처리 규칙 (받은 시점의 상태 기준)
    #
    #    상태                          S          L / R      B          P
    #    교차로 대기 / 교차로에서 정지  직진       회전       후진 통과  정지
    #    섹터에서 정지                 출발       거부(R3)   후진 출발  (이미 정지)
    #    섹터 전진 주행 / 교차로 진입  계속       거부(R3)   즉시 후진  즉시 정지
    #    섹터 후진 주행                전진 전환  거부(R3)   계속       즉시 정지
    #    회전 / 탈출 중                끝나고 적용(R4)  거부  끝나고 적용  즉시 정지
    #
    #  교차로 진입(J_VERIFY, J_APPROACH) 중에는 아직 '도착'으로 세지 않았으므로
    #  섹터 주행과 같게 처리하고, 이 교차로가 새 경로의 nodes[0] 이 된다 (R2).
    #  단 진입 동작을 끊고 후진하지 않도록 B 는 거부한다.

    def emit(self, event_type, **fields):
        """관제로 이벤트 알림 (연결 안 되어 있으면 무시)"""

        if self.link is None:
            return

        payload = {
            "type": event_type,
            "path_id": self.path_id,
            "seq": self.seq,
        }
        payload.update(fields)

        self.link.publish(TOPIC_EVENT, payload, qos=1)

    def at_junction(self):
        """교차로 위에 서 있어서 L/R 회전이 가능한 상태인지"""

        if self.state == ST_J_HOLD:
            return True

        if self.state == ST_STOP:
            return self.stopped_at_junction or self.ir == 7
            # 출발 전 N1 처럼 처음부터 교차로 위에 놓인 경우는 센서값(7)으로 판단

        return False

    def on_junction_reached(self):
        """
        교차로 중심에 멈춘 순간(J_HOLD 진입) 호출.
        도착 개수를 세고, 리스트에서 이 교차로의 명령을 꺼내 실행한다.
        """

        self.seq += 1

        index = self.plan_index

        if index < len(self.plan_cmds):

            cmd = self.plan_cmds[index]
            node = self.plan_nodes[index]
            self.plan_index += 1

        else:

            cmd = None
            node = None
            # 리스트를 다 썼거나 받은 경로가 없음

        self.emit("NODE_PASSED", index=index if node else None, node=node)

        if cmd is None:

            print("w=STRAIGHT x=REVERSE a=LEFT d=RIGHT")
            self.emit("HOLD")
            # 할 일이 없어 교차로에서 대기 (상태 보고는 STOP)
            return

        print(f"\n[NET] 교차로 {node} (#{index}) -> {cmd}", flush=True)

        if cmd == CMD_STOP:

            last = self.plan_index >= len(self.plan_cmds)
            self.stop_all("ARRIVED" if last else "PLAN_STOP")
            # 리스트 마지막의 P 는 목적지 도착, 중간의 P 는 관제가 시킨 정지
            return

        self.run_junction_command(cmd)

    def run_junction_command(self, cmd):
        """교차로 대기(J_HOLD) 상태에서 지침 실행 - 키보드 w/x/a/d 와 동일"""

        if cmd == CMD_STRAIGHT:
            self.start_exit(after_turn=False)

        elif cmd == CMD_BACK:
            self.start_reverse_exit()

        elif cmd == CMD_LEFT:
            self.start_turn("LEFT")

        elif cmd == CMD_RIGHT:
            self.start_turn("RIGHT")

    def handle_message(self, raw):
        """관제에서 온 메시지 1개 처리 (메인 루프에서 호출)"""

        path, error = parse_path(raw)

        if path is None:

            print(f"\n[NET] 형식 오류 ({error}): {raw[:80]!r}", flush=True)
            self.emit("CMD_REJECTED", reason=error, got_path_id=None)
            return

        pid = path["path_id"]
        start = path["start_cmd"]

        if pid == self.path_id:

            self.emit("CMD_REJECTED", reason="DUPLICATE", got_path_id=pid)
            # QoS 1 은 같은 메시지가 두 번 올 수 있음. 이미 받은 경로면 무시
            return

        if start != CMD_STOP and path["base_seq"] != self.seq:

            self.emit("CMD_REJECTED", reason="STALE_BASE_SEQ", got_path_id=pid)
            # 관제가 계산한 뒤 차가 교차로를 더 지났음 -> 관제가 다시 계산해야 함.
            # 정지(P)는 안전을 위해 기준이 어긋나도 항상 받음
            return

        reject = self.check_start_cmd(start)

        if reject is not None:

            self.emit("CMD_REJECTED", reason=reject, got_path_id=pid)
            return

        # ---- 수락: 경로 교체 (R2) ----

        self.path_id = pid
        self.plan_nodes = path["nodes"]
        self.plan_cmds = path["commands"]
        self.plan_index = 0
        self.deferred_cmd = None

        result = self.apply_start_cmd(start)

        print(
            f"\n[NET] 경로 {pid} 수락: start={start} -> {result}"
            f" nodes={self.plan_nodes} cmds={self.plan_cmds}"
            f" (state={self.state})",
            flush=True,
        )

        self.emit("CMD_ACCEPTED", start_cmd=start, start_result=result)

    def check_start_cmd(self, cmd):
        """start_cmd 를 지금 상태에서 실행할 수 있는지. 안 되면 거부 이유 반환"""

        if cmd == CMD_STOP:
            return None

        if cmd in (CMD_LEFT, CMD_RIGHT) and not self.at_junction():
            return "TURN_OUTSIDE_JUNCTION"
            # R3: 섹터에서는 회전 불가

        if cmd == CMD_BACK and self.state in (ST_J_VERIFY, ST_J_APPROACH):
            return "BUSY_JUNCTION_ENTRY"
            # 교차로 진입 동작 중 후진 전환은 하지 않음. 관제가 잠시 후 다시 보냄

        return None

    def apply_start_cmd(self, cmd):
        """
        start_cmd 실행 (R1). 반환값은 이벤트로 보낼 결과
          EXEC = 바로 실행 / CONTINUE = 하던 동작 유지 / DEFERRED = 동작 끝나고 실행 / OK = 정지
        """

        if cmd == CMD_STOP:

            if self.state != ST_STOP:
                self.stop_all("NET_STOP")

            return "OK"

        # 회전 / 탈출 중 -> 끝나고 실행 (R4)
        if self.state in (ST_J_TURN, ST_J_SETTLE, ST_J_EXIT, ST_R_EXIT):

            self.deferred_cmd = cmd
            return "DEFERRED"

        # 교차로 위 (대기 중이거나 교차로에서 정지)
        if self.at_junction():

            self.set_state(ST_J_HOLD)
            # 정지(STOP) 상태였어도 교차로 대기와 같게 취급해서 같은 동작 함수 사용

            self.run_junction_command(cmd)
            return "EXEC"

        # 섹터에서 정지
        if self.state == ST_STOP:

            self.junction_armed = True
            self.rearm_since = None

            if cmd == CMD_BACK:
                self.start_reverse()
            else:
                self.start_follow()

            self.start_boost()

            return "EXEC"

        # 섹터 전진 주행 / 교차로 진입 중
        if self.state in FOLLOW_STATES + (ST_J_VERIFY, ST_J_APPROACH):

            if cmd == CMD_BACK:
                self.start_reverse()
                return "EXEC"

            return "CONTINUE"

        # 섹터 후진 주행
        if self.state in REVERSE_STATES:

            if cmd == CMD_STRAIGHT:
                self.start_follow()
                return "EXEC"

            return "CONTINUE"

        return "CONTINUE"

    def apply_deferred(self):
        """회전/탈출이 끝나 섹터 주행으로 돌아오면 보류해 둔 start_cmd 실행 (R4)"""

        if self.deferred_cmd is None:
            return

        if self.state in (ST_J_TURN, ST_J_SETTLE, ST_J_EXIT, ST_R_EXIT):
            return

        cmd = self.deferred_cmd
        self.deferred_cmd = None

        result = self.apply_start_cmd(cmd)

        self.emit("DEFERRED_DONE", start_cmd=cmd, start_result=result)

    def report_state(self):
        """관제에 보고할 상태 (MOVING / STOP). 문서의 판정 규칙 표 기준"""

        if self.estop_active:
            return "STOP"

        if self.state in MOVING_STATES:
            return "MOVING"

        return "STOP"
        # J_HOLD(할 일 없이 대기), STOP

    def heartbeat(self, now):
        """0.5초마다, 그리고 MOVING/STOP 이 바뀌는 순간 상태 보고"""

        if self.link is None:
            return

        state = self.report_state()

        if (
            state == self.last_report
            and now - self.last_report_time < HEARTBEAT_INTERVAL
        ):
            return

        self.last_report = state
        self.last_report_time = now

        self.link.publish(
            TOPIC_STATUS,
            {
                "state": state,
                "path_id": self.path_id,
                "seq": self.seq,
                "index": self.plan_index,
            },
            qos=0,
        )

    # ======================================
    # 18-4. 배터리 전압 -> 출력 세트
    # ======================================

    def check_battery(self, now, force=False):
        """정지 상태에서만 호출. 전압을 재서 HIGH / LOW 출력 세트 선택"""

        if not BATTERY_CHECK_ENABLE or self.battery is None:
            return

        if not force and now - self.battery_checked < BATTERY_RECHECK_INTERVAL:
            return

        self.battery_checked = now

        try:
            volt = self.battery.read_voltage()
        except Exception as e:
            print(
                f"\n[BATTERY] 전압 읽기 실패 ({e}) -> {self.power_profile} 출력 유지",
                flush=True,
            )
            return

        self.battery_v = volt

        if self.power_profile == "LOW":
            return
            # 한 번 LOW 가 되면 끝날 때까지 유지

        new_profile = "LOW" if volt <= BATTERY_LOW_VOLTAGE else "HIGH"

        if force or new_profile != self.power_profile:

            apply_power_profile(new_profile)
            self.power_profile = new_profile

            print(
                f"\n[BATTERY] {volt:.2f}V -> {new_profile} 출력"
                f" (기준 {BATTERY_LOW_VOLTAGE}V 이하면 LOW)"
                f" | 직진 {FORWARD_SPEED} / 회전 {JUNCTION_TURN_SPEED}",
                flush=True,
            )

    # ======================================
    # 19. 키보드 제어
    # ======================================

    def handle_key(self, key):

        key = key.lower()

        # 종료
        if key == "q":

            self.stop_motor()
            return False

        # 언제든 즉시 정지
        if key == "s":

            self.stop_all("MANUAL_STOP")
            return True

        # 정지 상태에서 시작 (IR=0이어도 허용)
        if self.state == ST_STOP:

            if key == "w":

                self.junction_armed = True
                self.rearm_since = None

                self.start_follow()
                self.start_boost()

                if self.ir == 0:
                    print("\n[START WITH IR=0]", flush=True)

                elif self.ir == 7:
                    print("\n[START ON JUNCTION]", flush=True)

            elif key == "x":

                self.junction_armed = True
                self.rearm_since = None

                self.start_reverse()
                self.start_boost()

                if self.ir == 0:
                    print("\n[REVERSE START WITH IR=0]", flush=True)

                elif self.ir == 7:
                    print("\n[REVERSE START ON JUNCTION]", flush=True)

            return True

        # 교차로 대기 상태
        if self.state == ST_J_HOLD:

            if key == "w":
                self.start_exit(after_turn=False)

            elif key == "x":
                self.start_reverse_exit()

            elif key == "a":
                self.start_turn("LEFT")

            elif key == "d":
                self.start_turn("RIGHT")

            return True

        return True

    # ======================================
    # 20. 상태 로그
    # ======================================

    def print_status(self, now):

        if now - self.last_print < PRINT_INTERVAL:
            return

        if self.last_motor is None:
            motor_text = "None"
        else:
            fl, fr, rl, rr = self.last_motor
            motor_text = f"F({fl},{fr}) R({rl},{rr})"

        print(
            f"RAW={self.raw} | "
            f"IR={self.ir} | "
            f"STATE={self.state:<10} | "
            f"ACTION={self.action:<20} | "
            f"DIR={self.line_dir:>2} | "
            f"GAIN={self.steer_gain:.2f} | "
            f"PWR={self.power_profile} | "
            f"MOTOR={motor_text}",
            flush=True,
        )

        self.last_print = now

    # ======================================
    # 21. 종료
    # ======================================

    def close(self):

        self.stop_motor()

        if hasattr(self.motor, "close"):
            self.motor.close()

        if hasattr(self.infrared, "close"):
            self.infrared.close()

        if self.battery is not None:
            self.battery.close()


# ==========================================
# 22. 메인 실행
# ==========================================


# ==========================================
# 로그 파일 (터미널 출력을 그대로 파일에도 저장)  - 2026-12-03 추가
# ==========================================
#  터미널에 찍히는 모든 줄(0.1초마다 상태 줄 포함)에 '프로그램 시작 후 지난 시간(초)'을 붙여서
#  logs/car2_날짜_시간.log 에 저장. 누른 키와 에러도 같이 기록.
#  시작할 때 배터리 전압을 1초 동안 재서 중간값을 기록 (기록용. 주행 출력에는 영향 없음)
#  주행 동작은 하나도 바뀌지 않음

import os  # noqa: E402
import statistics  # noqa: E402
from datetime import datetime  # noqa: E402

LOG_FILE_ENABLE = True
# False 로 두면 파일 저장 안 함

LOG_DIR = "logs"
# 상대 경로면 이 파일이 있는 폴더 기준. 절대 경로도 가능
LOG_DIR_FALLBACK = os.path.expanduser("~/car_logs")
# LOG_DIR 에 못 쓰면 (권한 문제 등) 여기에 저장

LOG_NAME = "car2"
# 로그 파일 이름 앞부분

LOG_BATTERY_REF = True
# 시작할 때 배터리 전압 기록 (1초 동안 0.05초마다 재서 중간값, car3.py 와 같은 방식)
LOG_BATTERY_PCB_VERSION = 2
# 확장 보드 버전 (params.json 의 Pcb_Version)


class _TeeLog:
    """print 출력을 터미널과 로그 파일에 같이 씀 (파일에는 줄 앞에 지난 시간)"""

    def __init__(self, terminal, fh):
        self.terminal = terminal
        self.fh = fh
        self.t0 = time.monotonic()
        self.line_start = True

    def write(self, text):

        self.terminal.write(text)

        try:
            for part in text.splitlines(keepends=True):
                if self.line_start:
                    self.fh.write(f"{time.monotonic() - self.t0:8.2f}  ")
                self.fh.write(part)
                self.line_start = part.endswith("\n")
        except (OSError, ValueError):
            pass
            # SD 카드 오류 등으로 못 써도 주행은 계속

        return len(text)

    def flush(self):

        self.terminal.flush()

        try:
            self.fh.flush()
        except (OSError, ValueError):
            pass

    def file_only(self, message):
        """터미널에는 안 찍고 파일에만 한 줄"""

        try:
            if not self.line_start:
                self.fh.write("\n")
            self.fh.write(f"{time.monotonic() - self.t0:8.2f}  {message}\n")
            self.line_start = True
        except (OSError, ValueError):
            pass

    def isatty(self):
        return self.terminal.isatty()

    def fileno(self):
        return self.terminal.fileno()


_LOG = None


def start_file_log():
    """logs/ 에 이번 실행용 파일을 만들고 print 출력을 파일에도 복사. 파일 경로 반환"""

    global _LOG

    if not LOG_FILE_ENABLE:
        return None

    folder = LOG_DIR
    if not os.path.isabs(folder):
        folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), folder)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    fh = None

    for d in (folder, LOG_DIR_FALLBACK):
        try:
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, f"{LOG_NAME}_{stamp}.log")
            fh = open(path, "w", encoding="utf-8", buffering=1)
            break
        except OSError:
            continue

    if fh is None:
        print("[LOG] 로그 파일을 만들 수 없음 -> 파일 저장 없이 진행", flush=True)
        return None

    fh.write(f"# {LOG_NAME} 로그  시작 {datetime.now():%Y-%m-%d %H:%M:%S}\n")

    _LOG = _TeeLog(sys.stdout, fh)
    sys.stdout = _LOG

    return path


def log_file_only(message):

    if _LOG is not None:
        _LOG.file_only(message)


def stop_file_log():

    global _LOG

    if _LOG is None:
        return

    sys.stdout = _LOG.terminal

    try:
        _LOG.fh.close()
    except OSError:
        pass

    _LOG = None


def log_battery_reference():
    """기록용 배터리 전압 (1초 동안 재서 중간값). 주행 출력에는 영향 없음"""

    if not LOG_BATTERY_REF:
        return

    try:
        import smbus

        bus = smbus.SMBus(1)
    except Exception as e:
        print(f"[BATTERY 기록] 측정 불가 ({e})", flush=True)
        return

    scale = 3.3 / 255.0 * 3 if LOG_BATTERY_PCB_VERSION == 1 else 5.2 / 255.0 * 2
    ch = 2
    command = 0x84 | ((((ch << 2) | (ch >> 1)) & 0x07) << 4)

    values = []
    end = time.monotonic() + 1.0

    while time.monotonic() < end:

        try:
            bus.write_byte(0x48, command)
            last = bus.read_byte(0x48)

            for _ in range(10):
                value = bus.read_byte(0x48)
                if value == last:
                    break
                last = value

            volt = last * scale

            if 6.5 <= volt <= 8.6:
                values.append(volt)

        except Exception:
            pass

        time.sleep(0.05)

    try:
        bus.close()
    except Exception:
        pass

    if values:
        print(
            f"[BATTERY 기록] {statistics.median(values):.2f}V (1초 중간값, {len(values)}번:"
            f" 최소 {min(values):.2f} / 최대 {max(values):.2f})",
            flush=True,
        )
    else:
        print("[BATTERY 기록] 믿을 수 있는 전압값 없음", flush=True)


def main():

    car = None
    link = None
    fd = None
    old_settings = None

    log_path = start_file_log()

    try:

        car = Car()

        # 배터리 전압 재서 출력 세트 고르기 (모터 정지 상태)
        if BATTERY_CHECK_ENABLE:

            try:
                car.battery = BatteryMonitor()
            except Exception as e:
                print(
                    f"[BATTERY] ADC 연결 실패 ({e}) -> HIGH 출력으로 주행", flush=True
                )

            car.check_battery(time.monotonic(), force=True)

        log_battery_reference()
        # 기록용 (출력 세트는 위 check_battery 결과 그대로)

        if log_path:
            print(f"로그 파일: {log_path}", flush=True)

        if NET_ENABLE:
            link = ControlLink()
            car.link = link

        if sys.stdin.isatty():

            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)

            tty.setcbreak(fd)

        print("====================================")
        print(" FNK0043 STATE MACHINE FOLLOW")
        print("====================================")
        print("Forward (IR=2):", FORWARD_SPEED)
        print("Steer profile (Fin,Fout,Rin,Rout):")
        for lv, prof in STEER_PROFILE.items():
            print(f"  {lv:<7}", prof)
        print("Rear min (steer):", REAR_MIN_SPEED)
        print("Front inner min:", FRONT_INNER_MIN)
        print("Kick:", KICK_ENABLE, KICK_PROFILE, "after", STALL_DETECT_TIME, "s")
        print(
            "Start boost:",
            START_BOOST_ENABLE,
            START_BOOST_SPEED,
            "for",
            START_BOOST_TIME,
            "s",
        )
        print(
            "Steer decay:",
            STEER_DECAY_ENABLE,
            f"| {STEER_DECAY_TIME}s -> floor {STEER_DECAY_FLOOR}",
        )
        print("Approach:", JUNCTION_APPROACH_TIME)
        print("Left turn:", LEFT_90_TIME)
        print("Right turn:", RIGHT_90_TIME)
        print("Turn exit:", TURN_EXIT_TIME)
        print("Reverse:", REVERSE_SPEED, "| steer:", REVERSE_STEER_PROFILE)
        print(
            "Reverse approach:",
            REVERSE_JUNCTION_APPROACH_TIME,
            "| lost stop:",
            REVERSE_LOST_STOP_TIME,
        )
        print("====================================")
        if car.battery_v is not None:
            print(
                f"Battery: {car.battery_v:.2f}V -> {car.power_profile} 출력"
                f" (LOW <= {BATTERY_LOW_VOLTAGE}V)"
            )
        else:
            print(f"Battery: 측정 안 함 -> {car.power_profile} 출력")
        print("====================================")
        print("w=START / STRAIGHT")
        print("x=REVERSE")
        print("a=LEFT")
        print("d=RIGHT")
        print("s=STOP")
        print("q=QUIT")
        print("====================================")
        if NET_ENABLE:
            print(
                f"관제 통신: MQTT {MQTT_BROKER_IP}:{MQTT_PORT} (토픽 agv/{AGV_ID}/...)"
            )
            print("관제 행동: S=직진 L=좌 R=우 P=정지 B=후진")
            print("====================================")

        running = True

        while running:

            now = time.monotonic()

            # 센서 읽기
            car.raw = car.infrared.read_all_infrared()
            car.ir = correct_ir(car.raw)

            # 키보드 입력
            if fd is not None:

                readable, _, _ = select.select([sys.stdin], [], [], 0)

                if readable:

                    key = sys.stdin.read(1)

                    log_file_only(f"[KEY] {key!r}")

                    running = car.handle_key(key)

                    if not running:
                        break

            # 관제 경로
            if link is not None:

                for status in link.poll_status():

                    if status == "CONNECTED":
                        car.last_report = None
                        # 재접속하면 다음 루프에서 바로 상태 보고
                    # 끊겨도 정지하지 않음 (받은 리스트대로 계속 주행)

                for raw in link.poll_messages():
                    car.handle_message(raw)

                car.apply_deferred()
                # 회전/탈출 중 받아 둔 start_cmd 가 있으면 동작이 끝난 뒤 실행 (R4)

            # 정지 상태에서만 배터리 재측정 (달리는 중에는 출력 세트를 바꾸지 않음)
            if car.state == ST_STOP:
                car.check_battery(now)

            # 상태별 실행
            state = car.state

            if state in FOLLOW_STATES:
                car.follow_step(car.ir, now)

            elif state == ST_J_VERIFY:
                car.verify_junction(car.ir, now)

            elif state == ST_J_APPROACH:
                car.approach_step(now)

            elif state == ST_J_TURN:
                car.turn_step(now)

            elif state == ST_J_SETTLE:
                car.settle_step(now)

            elif state == ST_J_EXIT:
                car.exit_step(car.ir, now)

            elif state in REVERSE_STATES:
                car.reverse_step(car.ir, now)

            elif state == ST_R_EXIT:
                car.reverse_exit_step(car.ir, now)

            # STOP / J_HOLD 는 정지 유지

            car.heartbeat(now)
            # 상태 보고 (0.5초마다 + MOVING/STOP 이 바뀌는 순간)

            car.print_status(now)

            time.sleep(SENSOR_INTERVAL)

    except KeyboardInterrupt:

        print("\n[INTERRUPTED]")

    except Exception:

        traceback.print_exc()

        if _LOG is not None:
            traceback.print_exc(file=_LOG.fh)

    finally:

        if car is not None:
            car.close()

        if link is not None:
            link.close()

        if fd is not None and old_settings is not None:

            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

        print("\n[MOTORS STOPPED]")

        if log_path:
            print(f"로그 저장됨: {log_path}", flush=True)

        stop_file_log()


if __name__ == "__main__":
    main()
