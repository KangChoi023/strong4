# ==========================================
# car4-retry.py  - 파이카 주행 통합본 (car4-turn-pulse.py + 후진 후 방향 바꿔서 재시도)
#   (car4-turn-pulse.py = 후진해서 라인 찾으면 같은 방향으로 그대로 다시 전진하던 버전 -> 앞뒤 반복)
#   (car4-line-correc.py = 같은 내용에서 라인 놓치면 제자리 좌우 탐색하던 버전)
# ==========================================
#  기반 : car_control_mqtt.py / car_control_mqtt_ver1.py (상태 머신 + 후진 + MQTT 관제)
#  추가 : car1.py 의 조향 점진적 하강(감쇠)
#
#  계보 : car.py -> car_1.py (후진 추가) -> car_control_mqtt.py (관제 추가)
#                              \-> car1.py (조향 감쇠 추가)
#  car_previous / car_before_final / car_backup 은 이전 구조(좌우 2값 제어)라 합치지 않음
#  실행: motor.py, infrared.py, pca9685.py 와 같은 폴더에서 python3 car4-retry.py
#
#  car4-retry 에서 바꾼 것
#    - 후진해서 라인(또는 교차로 검은 영역)을 찾으면, 다시 전진하기 전에 제자리에서 조금 돌아 방향을 바꿈.
#      같은 자리에서 또 놓치면 반대쪽으로 더 크게 -> 그래도 안 되면 정지 (2-2. 참고)
#      예전에는 같은 방향으로 다시 나가서 똑같이 놓치고 후진하기를 반복 (앞뒤 와리가리)
#    - 회전 후 맞추기: 옛 라인 / 검은 영역 가장자리가 011 / 110 으로 보이는 것을 '가운데 근처'로 잘못 보던 것 수정
#
#  car4-turn-pulse 에서 바꾼 것
#    - 회전 후 맞추기(ALIGN)를 '조금 돌고 멈춰서 확인' 반복으로 (ALIGN_MODE = "pulse")
#      예: 우회전이 덜 돌아 000 -> 오른쪽으로 0.1초 돌고 멈춤 -> 센서 확인 -> 010 이면 전진
#
#  car4 (2026-12-03, car3_bias50.py 에서 바꾼 것)
#    - 회전값: 좌 0.65초 / 우 0.65초 / 회전 출력 1500 / 전진 보정 50 (turn_test 결과)
#    - 라인 놓치면 뒤로 (2-2. 참고): 예전에는 라인을 놓친 채 앞으로 돌면서 계속 찾아서
#      경로에서 점점 멀어짐 -> 0.1초 넘게 못 찾으면 멈추고 살짝 후진해서 라인을 다시 잡음.
#      못 찾으면 엉뚱한 데로 가지 않도록 정지. (제자리 좌우 탐색 SWEEP 은 기본 끔)
#    - 회전 후 새 라인 위에 있으면 바로 라인트레이싱 (예전: 0.12초 동안 무조건 직진해서
#      각도가 조금 틀어져 있으면 그 사이에 라인을 벗어남)
#    - 회전 후 맞추기(ALIGN) 수정: 덜 돌아서 원래 직진 라인(옛 라인)이 반대쪽에 보일 때
#      '너무 돎'으로 잘못 보고 되돌아가 옛 라인에 맞추던 문제 -> 회전 방향으로 더 돌게 함
#
#  2026-12-03 추가
#    - 배터리 전압별 출력 (3-2. 참고): 기준 전압(7.26V) / 지금 전압 비율만큼 모터 출력을 바꿈
#    - 터미널 출력 줄임: 시작할 때 배터리 전압을 맨 먼저 표시, 주기적 상태 줄은 기본 끔 (1. 터미널 출력)
#    - 로그 파일: 예전에 0.1초마다 터미널에 찍히던 상태 줄 + 모든 메시지를 logs/ 폴더에 저장
#    - 배터리 측정 안정화: 시작할 때 1초 동안 여러 번 재서 중간값, 정지 중에는 최근 2초 중간값,
#      0.1V 미만 차이는 무시 (켜지는 순간 전압이 처져서 0.2V 낮게 읽히던 문제)
#    - 회전 마무리를 센서로: 새 라인이 가운데 오면 일찍 멈춤 + 회전 후 라인이 가운데 오도록
#      천천히 맞추기(ALIGN) + 탈출 탐색 방향 이어받기 + 라인 놓침 중 킥 끔 (2-1. 참고)
#    (키 배치는 원래대로: w 전진 / x 후진 / a 좌 / d 우 / s 정지 / q 종료)
#    - 출발 보정: 정지 상태에서 출발할 때 0.15초 동안 출력을 올렸다가 원래대로 (1. 참고)
# ==========================================

import os
import sys
import time
import statistics
from collections import deque
from datetime import datetime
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
#  [라인 놓침] - 라인을 본 뒤 IR == 0 이 LINE_GAP_HOLD_TIME 넘게 이어지면
#    BACKUP : 멈추고 살짝 후진 -> 라인이 보이면 DRIVE / STEER, 못 찾으면 STOP
#    RETRY_TURN : 후진으로 찾은 뒤 제자리에서 조금 돌고 다시 전진 (재시도마다 방향 / 크기 바꿈)
#    SEARCH : (SWEEP_ENABLE 일 때만) 후진으로 못 찾으면 제자리 좌우 탐색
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
ST_J_ALIGN = "J_ALIGN"
ST_J_EXIT = "J_EXIT"
ST_R_DRIVE = "R_DRIVE"
ST_R_STEER = "R_STEER"
ST_R_EXIT = "R_EXIT"
ST_BACKUP = "BACKUP"  # 라인 놓침 -> 멈추고 살짝 후진
ST_RETRY_TURN = "RETRY_TURN"  # 후진 후 제자리에서 조금 돌아 방향 바꿈
ST_SEARCH = "SEARCH"  # (선택) 후진으로 못 찾으면 제자리 좌우 탐색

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
    ST_J_ALIGN,
    ST_J_EXIT,
    ST_R_EXIT,
    ST_BACKUP,
    ST_RETRY_TURN,
    ST_SEARCH,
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
KICK_ON_LINE_LOST = False
# 라인을 놓친 채 탐색 중(IR=0)일 때도 킥을 할지. 탐색 중에는 센서값이 계속 0 이라 멈춘 걸로 잘못 보고
# 킥이 들어가서 탐색 회전을 약하게 만들었음 -> 기본 끔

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
LINE_GAP_HOLD_TIME = 0.10
# (car3 는 0.12)

# ------------------------------------------
# 2-2. 라인 놓치면 뒤로 (BACKUP)
# ------------------------------------------
# 라인을 놓친 채 앞으로 가면 각도가 조금만 틀어져도 경로에서 점점 멀어짐.
# LINE_GAP_HOLD_TIME(0.1초) 안에 못 찾으면 멈추고 똑바로 후진 -> 방금 지나온 라인이 센서에 들어오면 멈춤
# -> 놓치기 전 조향 방향을 이어받아 다시 전진 라인트레이싱.
# BACKUP_MAX_TIME 안에 못 찾으면 정지 (라인 위에 놓고 w). SWEEP_ENABLE 이면 제자리 좌우 탐색을 한 번 더 해봄.
# 출발할 때부터 라인이 안 보이던 경우(아직 라인을 한 번도 못 봄)는 예전처럼 앞으로 가며 찾음
BACKUP_ENABLE = True
BACKUP_SPEED = 450
# 후진 출력 (배터리 배율 적용). 멈춘 상태에서 출발하므로 출발 보정(START_BOOST)도 같이 적용
BACKUP_MAX_TIME = 0.7
# 최대 후진 시간 (초). 놓치기 전 전진한 거리보다 충분히 길게
#   (0.5 는 회전 후 탈출에서 놓쳤을 때 검은 영역까지 못 돌아옴)
RETRY_TURN_TIME = 0.10
# 후진해서 찾은 뒤 다시 전진하기 전에 제자리에서 도는 시간 (초). 재시도마다 커짐
#   1번째: 기준 방향으로 0.1초 / 2번째: 반대로 0.2초 / 3번째: 기준 방향으로 0.3초
#   -> 처음 방향 기준 +1칸, -1칸, +2칸 으로 매번 다른 방향으로 나가 봄
#   기준 방향: 놓치기 직전 라인이 보인 쪽 -> 모르면 방금 교차로에서 돈 방향 (덜 도는 경우가 많음) -> 그것도 없으면 왼쪽
RETRY_TURN_AFTER_TURN = 2.0
# 교차로 회전이 끝나고 이 시간(초) 안에 놓치면 '회전이 덜/더 된 것'으로 보고 회전 방향을 기준으로 씀
RECOVER_MAX_REPEAT = 3
RECOVER_RESET_TIME = 1.0
# 라인을 다시 잡은 뒤 RECOVER_RESET_TIME 안에 또 놓치기를 RECOVER_MAX_REPEAT 번 넘게 반복하면 정지
# (잡았다 놓쳤다 무한 반복 방지)

# ------------------------------------------
# 2-3. (선택) 후진으로 못 찾으면 제자리 좌우 탐색 (SWEEP) - 기본 끔
# ------------------------------------------
#   1) 마지막으로 라인을 본 쪽으로 SWEEP_SMALL_TIME 만큼 회전
#   2) 반대쪽으로 2배 (반대편 같은 각도까지)
#   3) 더 넓게 SWEEP_WIDE_TIME 만큼 양쪽 확인 후 가운데로 돌아옴
#   4) 그래도 없으면 정지 (엉뚱한 곳으로 가는 것보다 안전) -> 라인 위에 놓고 w
# 라인이 옆 센서에 들어오면 가운데(2)에 올 때까지 조금 더 돌고 라인트레이싱 재개.
# 출발할 때부터 라인이 안 보이던 경우(아직 라인을 한 번도 못 봄)는 예전처럼 앞으로 가며 찾음
SWEEP_ENABLE = False
# True 면 후진으로 못 찾았을 때 제자리 좌우 탐색 (12/03 테스트에서 잘 안 돼서 끔)
SWEEP_SPEED = 1500
# 제자리 탐색 회전 출력 (배터리 배율 적용). 교차로 회전과 같은 출력 (제자리에서 확실히 도는 값)
#   1300 은 첫 주행에서 3초 동안 센서에 라인이 한 번도 안 걸림 -> 거의 안 돈 것으로 보여 올림
#   라인을 휙 지나치면 내림
SWEEP_SMALL_TIME = 0.20
# 1차 탐색 한쪽 회전 시간 (초). 대략 25도 (교차로 회전 0.65초 = 90도 기준 어림값)
SWEEP_WIDE_TIME = 0.40
# 2차 탐색 한쪽 회전 시간 (초). 대략 50도. 너무 크면 옆 교차로 라인을 잡을 수 있음
SWEEP_CENTER_TIME = 0.25
# 라인이 옆 센서에 보인 뒤 가운데(2)까지 더 도는 최대 시간 (초)

SENSOR_INTERVAL = 0.02

# ------------------------------------------
# 터미널 출력
# ------------------------------------------
# 기본: 시작할 때 배터리 전압 + 키 안내, 그 뒤에는 교차로 대기 / 정지 / 배터리 같은 큰 일만 출력
STATUS_PRINT = "off"
#   "off"    : 센서·모터 상태 줄 안 찍음 (기본)
#   "change" : 상태·센서값·동작이 바뀔 때만 한 줄 (PRINT_INTERVAL 보다 자주 찍지 않음)
#   "all"    : PRINT_INTERVAL 마다 한 줄 (예전처럼)
PRINT_INTERVAL = 0.2

LOG_DETAIL = False
# True 면 자잘한 메시지도 출력 (DRIVE<->STEER 같은 상태 전환, 라인 놓침/복귀, 킥,
#   교차로 확인, 시작할 때 전체 설정값). 튜닝 / 디버깅할 때만 켜기

# ------------------------------------------
# 로그 파일
# ------------------------------------------
# 터미널 설정과 상관없이 파일에는 전부 저장:
#   - LOG_FILE_INTERVAL 마다 예전 형식 상태 줄 (RAW / IR / STATE / ACTION / DIR / GAIN / PWR / MOTOR)
#   - 자잘한 메시지까지 모든 메시지, 누른 키, 에러
#   - 줄 맨 앞은 프로그램 시작 후 지난 시간 (초)
# 실행할 때마다 새 파일: logs/<파일이름>_20261203_113000.log (예: car4_20261203_113000.log)
# 1시간 주행에 약 5MB. 오래된 파일은 가끔 지울 것
LOG_FILE_ENABLE = True
LOG_DIR = "logs"
# 상대 경로면 이 파일이 있는 폴더 기준. 절대 경로도 가능 (예: "/home/linux/car_logs")
LOG_FILE_INTERVAL = 0.10
# 상태 줄 저장 주기 (초). 예전 터미널 출력과 같은 0.1초

REVERSE_SENSOR = True


# ==========================================
# 2. 교차로 설정
# ==========================================

JUNCTION_CONFIRM_TIME = 0.08
JUNCTION_REARM_TIME = 0.30

JUNCTION_APPROACH_SPEED = 450
JUNCTION_APPROACH_TIME = 0.25
# (car.py / car1.py 는 0.35)
# 교차로 회전 속도는 배터리 7.26V 에서 맞춘 값 (12/03)

JUNCTION_TURN_SPEED = 1500
# 7.26V 에서 잘 맞은 값. 실제 출력은 배터리 전압에 따라 자동으로 바뀜 (3-2. 참고)
# (다른 파일: car2.py 1480 / car_control_mqtt_ver1.py 1520 / car.py, car1.py 1800)
JUNCTION_TURN_FORWARD_BIAS = 50
# 회전할 때 양쪽 바퀴에 더하는 전진 출력 (예전 값 150)
#   150 이면 돌면서 앞으로 밀려 나가서, 센서가 새 라인 가운데에 와도 차는 90도보다 더 돈 상태가 됨
#   0 = 제자리 회전 (회전 마무리(2-1)를 센서로 하므로 0 권장). turn_test.py 로 150 과 비교 가능

LEFT_90_TIME = 0.65
RIGHT_90_TIME = 0.65
# 12/03 turn_test (7.55V, 출력 1500, 전진 보정 50) 에서 좌우 모두 0.65 가 가장 나음
# (car.py / car1.py 는 둘 다 0.75)

TURN_SETTLE_TIME = 0.10

# ------------------------------------------
# 2-1. 회전 마무리 (센서로 새 라인 확인)
# ------------------------------------------
# 바닥 상태에 따라 같은 시간을 돌아도 노드마다 각도가 달라서,
# 회전 시간(LEFT/RIGHT_90_TIME)은 '대략 90도'로 두고 센서로 마무리한다.
#
#  1) 일찍 멈춤 : 회전 시간의 TURN_EARLY_STOP_RATIO 이상 돈 뒤
#                 새 라인이 회전 방향 쪽(좌회전 4/6, 우회전 1/3)에서 들어와 가운데(2)에 오면 바로 멈춤.
#                 가운데를 못 보고 반대쪽(좌회전 3/1)으로 넘어가도 바로 멈춤 -> 너무 도는 것 방지
#  2) 회전 후 맞추기(ALIGN) : 멈춘 뒤 라인이 가운데가 아니면 ALIGN_SPEED 로 천천히 제자리 회전
#        라인이 회전 방향 쪽에 보임 / 안 보이고 회전 중에도 못 봄   -> 덜 돎   -> 같은 방향으로 더 돎
#        라인이 반대쪽에 보임 / 안 보이는데 회전 중에 지나친 적 있음 -> 너무 돎 -> 반대로 되돌림
#        라인이 가운데(2)에 오거나, 가운데를 지나 반대쪽에 보이면 멈춤
#        ALIGN_MAX_TIME 안에 못 찾으면 그만두고 탈출 (마지막으로 본 라인 방향을 탈출 탐색에 넘김)
#        센서가 교차로 검은 영역(7) 위면 맞출 수 없으므로 바로 탈출
#  3) 탈출 탐색 방향 : 회전 / 맞추기에서 마지막으로 본 라인 방향을 이어서 사용
#                      (예전에는 탈출할 때 방향 기록을 지워서 엉뚱하게 직진 탐색했음)
TURN_EARLY_STOP_ENABLE = True
TURN_EARLY_STOP_RATIO = 0.6
# 회전 시간의 이 비율 이상 돈 뒤부터 일찍 멈춤 허용 (처음에 보이는 옛 라인에 속지 않도록)
TURN_DETECT_START_RATIO = 0.3
# 이 비율 이상 돈 뒤에 회전 방향 쪽에서 보인 라인만 '새 라인' 으로 인정

ALIGN_ENABLE = True
ALIGN_MODE = "pulse"
#   "pulse" : 회전 출력으로 ALIGN_PULSE_TIME 만큼 돌고 멈춰서 센서 확인 -> 가운데 올 때까지 반복
#             000 (라인 아직 안 옴)            -> 같은 방향으로 0.1초 더
#             001 / 100 (도는 쪽에 라인 가까이) -> 같은 방향으로 0.05초 더 (지나치지 않게)
#             010 / 011 / 110 (가운데 근처)     -> 멈추고 전진 (조금 틀어진 건 라인트레이싱 조향이 맞춤)
#             가까이 본 라인이 반대쪽으로 넘어감 -> 반대로 0.05초
#   "slow"  : 예전 방식. ALIGN_SPEED 로 천천히 계속 돌다가 가운데 오면 멈춤
ALIGN_PULSE_SPEED = 1500
# 끊어서 돌 때 출력 (배터리 배율 적용). 교차로 회전과 같은 값 (짧게 줘도 확실히 움직이는 값)
ALIGN_PULSE_TIME = 0.10
# 라인이 안 보일 때 한 번에 도는 시간 (초)
ALIGN_PULSE_NEAR_TIME = 0.05
# 라인이 옆 센서에 보여서 가까울 때 한 번에 도는 시간 (초)
ALIGN_PULSE_WAIT = 0.08
# 멈춘 뒤 센서를 읽기 전 기다리는 시간 (초). 관성으로 밀리는 것이 멈추도록
ALIGN_PULSE_MAX = 6
# 최대 반복 횟수. 넘으면 그만두고 탈출 (탈출 후 라인 없으면 후진해서 찾음)
ALIGN_SPEED = 1000
# (slow 방식) 회전 후 맞추기 제자리 회전 출력 (배터리 배율 적용). 차가 안 돌면 올리고, 지나치면 내림
ALIGN_MAX_TIME = 0.8
# (slow 방식) 맞추기 최대 시간 (초)
# 맞추기 최대 시간 (초)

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
#  모터 출력값은 PWM 비율이라, 모터가 실제로 받는 전압은 대략 '출력값 x 배터리 전압'.
#  배터리가 내려가면 같은 출력값이어도 힘이 약해지고, 시간 기준 90도 회전이 덜 돎.
#  -> 위 1~3-1 의 출력값을 맞춘 배터리 전압(POWER_REF_VOLTAGE)을 기준으로
#     실제 출력 = 적힌 출력값 x (기준 전압 / 지금 전압)
#     예) 기준 7.26V : 8.4V -> x0.86 / 8.0V -> x0.91 / 7.6V -> x0.96 / 7.0V -> x1.04 / 6.8V -> x1.07
#
#  - 속도(출력) 값만 키우고 시간 값(90도 회전 0.70초 등)은 그대로
#    -> 전압이 바뀌어도 같은 시간에 같은 거리 / 각도가 나오도록
#  - 전압 측정 (값이 순간적으로 처지거나 흔들리는 것을 피하려고 여러 번 재서 중간값 사용)
#    시작할 때     : BATTERY_STARTUP_TIME 동안 기다리며 여러 번 재서 중간값
#                    (켜지는 순간에는 파이가 바빠서 전압이 0.2V 정도 처져 보임)
#    정지 / 교차로 대기 중 : BATTERY_SAMPLE_INTERVAL 마다 1번씩 재고,
#                    BATTERY_WINDOW 개가 모이면(= 멈춘 뒤 2초) 그 중간값으로 판단
#  - 달리는 중에는 재지도, 배율을 바꾸지도 않음 (멈춘 순간부터 다시 모음)
#  - 지금 배율을 정한 전압과 BATTERY_DEADBAND 이상 차이 날 때만 배율을 바꿈 (측정 오차 무시)
#  - 전압이 BATTERY_VALID_MIN ~ MAX 밖이면 잘못 읽은 것으로 보고 무시
#  - 배율은 POWER_SCALE_MIN ~ MAX 로 제한 (잘못 읽어서 출력이 폭주하는 것 방지)
#  - 전압을 못 읽으면 경고만 출력하고 x1.00 (적힌 값 그대로) 로 주행

BATTERY_CHECK_ENABLE = True
# False 로 두면 전압을 재지 않고 항상 적힌 값 그대로 (x1.00)

POWER_REF_VOLTAGE = 7.26
# 위 1~3-1 의 출력값을 맞춘 배터리 전압 (12/03, 7.26V 에서 회전 1500 이 잘 맞음)
# 다시 튜닝하면 그때 잰 전압으로 바꿀 것

POWER_SCALE_MIN = 0.85
POWER_SCALE_MAX = 1.20
# 배율 하한 / 상한

BATTERY_VALID_MIN = 6.5
BATTERY_VALID_MAX = 8.6
# 믿을 수 있는 전압 범위 (18650 2개 직렬: 완충 8.4V). 밖이면 측정 오류로 보고 무시

BATTERY_PCB_VERSION = 2
# 확장 보드 버전 (params.json 의 Pcb_Version 과 같게). 전압 환산 계수가 달라짐
#   1 -> 측정값 x 3.3V 기준 x 3 / 2 -> 측정값 x 5.2V 기준 x 2  (Freenove adc.py / test.py 와 같은 계산)

BATTERY_STARTUP_TIME = 1.0
# 시작할 때 이 시간(초) 동안 0.05초마다 재서 중간값 사용

BATTERY_SAMPLE_INTERVAL = 0.2
# 정지 / 교차로 대기 중 재는 간격 (초)

BATTERY_WINDOW = 10
# 최근 몇 개 값의 중간값으로 판단할지 (0.2초 x 10 = 멈춘 뒤 2초)

BATTERY_DEADBAND = 0.10
# 지금 배율을 정한 전압과 이만큼(V) 이상 차이 날 때만 배율을 바꿈

BATTERY_MEASURE_STATES = (ST_STOP, ST_J_HOLD)
# 전압을 재는 상태 (모터가 멈춰 있는 상태만)

POWER_SCALE_KEYS = (
    "FORWARD_SPEED",
    "SEARCH_FORWARD_SPEED",
    "STEER_PROFILE",
    "FRONT_INNER_MIN",
    "KICK_PROFILE",
    "START_BOOST_SPEED",
    "FOLLOW_MAX_SPEED",
    "JUNCTION_APPROACH_SPEED",
    "JUNCTION_TURN_SPEED",
    "JUNCTION_TURN_FORWARD_BIAS",
    "ALIGN_SPEED",
    "ALIGN_PULSE_SPEED",
    "SWEEP_SPEED",
    "BACKUP_SPEED",
    "TURN_EXIT_SPEED",
    "EXIT_SEARCH_SPEED",
    "REVERSE_SPEED",
    "REVERSE_STEER_PROFILE",
)
# 배율을 곱할 출력 설정 (시간 / 센서 / 변화량 제한 설정은 그대로)

POWER_BASE = {name: globals()[name] for name in POWER_SCALE_KEYS}
# 기준 전압에서의 값 = 위에 적힌 값 그대로 (자동으로 복사. 직접 고칠 필요 없음)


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


LOG_FH = None
# 열린 로그 파일 (open_log_file 에서 염)

LOG_T0 = time.monotonic()
# 로그 시간 기준 (프로그램 시작 시각)


def open_log_file():
    """logs/ 폴더에 이번 실행용 로그 파일을 만듦. 실패하면 경고만 하고 파일 없이 진행"""

    global LOG_FH, LOG_T0

    if not LOG_FILE_ENABLE:
        return None

    folder = LOG_DIR
    if not os.path.isabs(folder):
        folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), folder)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    script = os.path.splitext(os.path.basename(__file__))[0]
    path = os.path.join(folder, f"{script}_{stamp}.log")
    # 로그 파일 이름 = 실행한 파일 이름 (예: car3_bias50_20261203_143000.log)

    try:
        os.makedirs(folder, exist_ok=True)
        LOG_FH = open(path, "w", encoding="utf-8", buffering=1)
        # buffering=1 : 한 줄마다 바로 파일에 씀 (갑자기 꺼져도 그 전까지는 남음)
    except OSError as e:
        print(
            f"[LOG] 로그 파일을 만들 수 없음 ({e}) -> 파일 저장 없이 진행", flush=True
        )
        LOG_FH = None
        return None

    LOG_T0 = time.monotonic()
    LOG_FH.write(f"# {script}.py 로그  시작 {datetime.now():%Y-%m-%d %H:%M:%S}\n")
    return path


def log_file(message):
    """로그 파일에만 한 줄 (앞에 지난 시간)"""

    if LOG_FH is None:
        return

    try:
        LOG_FH.write(f"{time.monotonic() - LOG_T0:8.2f}  {message}\n")
    except (OSError, ValueError):
        pass
        # SD 카드 오류 등으로 못 써도 주행은 계속


def close_log_file():

    global LOG_FH

    if LOG_FH is None:
        return

    try:
        LOG_FH.close()
    except OSError:
        pass

    LOG_FH = None


def log(message, detail=False):
    """
    터미널 + 로그 파일 출력.
    파일에는 항상 기록. 터미널에는 detail=True 인 메시지는 LOG_DETAIL 이 켜져 있을 때만
    """

    log_file(message)

    if detail and not LOG_DETAIL:
        return

    print(message, flush=True)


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


def scale_value(value, scale):
    """숫자 / 튜플 / dict 안의 숫자에 배율을 곱해 정수로 (구조는 그대로)"""

    if isinstance(value, dict):
        return {k: scale_value(v, scale) for k, v in value.items()}

    if isinstance(value, tuple):
        return tuple(scale_value(v, scale) for v in value)

    return int(round(value * scale))


def apply_power_scale(scale):
    """기준 전압 값(POWER_BASE)에 배율을 곱해 출력 설정을 바꿈. 각 함수는 실행할 때 설정값을 읽음"""

    for name, base in POWER_BASE.items():
        globals()[name] = scale_value(base, scale)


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
        """전압 1번 읽기 (V)"""

        return round(self._read_once(), 2)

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

        print(f"[NET] 브로커 접속 시도: {MQTT_BROKER_IP}:{MQTT_PORT}", flush=True)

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

            print(f"[NET] 브로커 접속 거부: {reason_code}", flush=True)
            return

        client.subscribe(TOPIC_CMD, qos=1)
        # 재접속할 때마다 다시 구독해야 함 (그래서 여기서 구독)

        client.publish(TOPIC_ONLINE, "online", qos=1, retain=True)

        print(f"[NET] 브로커 연결됨: {MQTT_BROKER_IP}", flush=True)

        self.status.put("CONNECTED")

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):

        print(f"[NET] 브로커 연결 끊김 ({reason_code}) - 주행은 계속", flush=True)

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

        # 회전 마무리 (센서 확인 / 맞추기)
        self.turn_direction = None  # "LEFT" / "RIGHT"
        self.turn_sign = 0  # 좌회전 -1 / 우회전 1 (새 라인이 들어오는 쪽)
        self.turn_new_line = False  # 회전 중 새 라인이 회전 방향 쪽에서 보였는지
        self.turn_passed = False  # 회전 중 새 라인 가운데를 지나쳤는지
        self.turn_last_side = None  # 회전 / 맞추기 중 마지막으로 본 라인 방향 (-1 / 1)
        self.turn_elapsed = 0.0  # 실제로 돈 시간
        self.turn_end = ""  # 회전이 끝난 이유
        self.align_started = 0.0
        self.align_sign = 0  # 맞추기 회전 방향 (-1 왼쪽 / 1 오른쪽)
        self.align_seen = False  # 맞추기 중 라인이 다가오는 쪽이나 가운데에 보였는지
        self.align_result = ""
        self.align_pulses = 0  # (pulse 방식) 끊어서 돈 횟수
        self.align_moving = False  # (pulse 방식) 지금 도는 중인지 (False = 멈춰서 대기)
        self.align_phase_started = 0.0
        self.align_pulse_len = 0.0
        self.hold_after_turn = False
        # True 면 회전 / 맞추기 후 탈출하지 않고 교차로 대기(J_HOLD) (turn_test.py 용)

        # 교차로 탈출
        self.exit_started = 0.0
        self.exit_duration = 0.0
        self.exit_speed = 0

        self.exit_after_turn = False
        self.exit_min_forward = 0.0  # 탈출할 때 라인을 무시하고 직진하는 시간
        self.exit_line_since = None
        self.exit_last_direction = None

        # 라인 놓침 제자리 탐색 (SEARCH)
        self.line_seen = False  # 라인트레이싱 시작 후 라인을 한 번이라도 봤는지
        self.sweep_phases = []  # [(방향, 시간), ...] 차례로 회전
        self.sweep_index = 0
        self.sweep_dir = 0  # 지금 도는 방향 (-1 왼쪽 / 1 오른쪽)
        self.sweep_started = 0.0
        self.sweep_phase_started = 0.0
        self.sweep_phase_time = 0.0
        self.sweep_seen_at = None  # 도는 방향 쪽 센서에 라인이 처음 보인 시각
        self.sweep_reason = ""
        self.backup_started = 0.0
        self.backup_dir = 0  # 놓치기 전 조향 방향 (다시 전진할 때 이어받음)
        self.recover_reason = ""
        self.recover_repeat = 0  # 짧은 시간 안에 연속으로 놓친 횟수
        self.recover_done_at = -1e9  # 마지막으로 라인을 다시 잡은 시각
        self.retry_base = -1  # 재시도 기준 방향 (-1 왼쪽 / 1 오른쪽)
        self.retry_dir = 0  # 이번 재시도에서 도는 방향
        self.retry_time = 0.0  # 이번 재시도에서 도는 시간
        self.retry_started = 0.0
        self.retry_moving = False
        self.retry_found_ir = 0
        self.last_turn_sign = 0  # 마지막 교차로 회전 방향 (-1 좌 / 1 우)
        self.last_turn_at = -1e9  # 마지막 교차로 회전이 끝난 시각

        self.last_print = 0.0
        self.last_status = None  # 마지막으로 찍은 (상태, 센서, 동작)
        self.last_file_status = -1e9  # 로그 파일에 상태 줄을 마지막으로 쓴 시각

        # 배터리 / 출력 세트
        self.battery = None  # BatteryMonitor (main 에서 연결)
        self.battery_v = None  # 마지막으로 잰 전압
        self.power_scale = 1.0  # 지금 출력 배율 (기준 전압 / 측정 전압)
        self.battery_samples = deque(maxlen=BATTERY_WINDOW)  # 멈춘 뒤 모은 전압값
        self.battery_next = 0.0  # 다음에 잴 시각
        self.scale_volt = None  # 지금 배율을 정할 때 쓴 전압
        self.battery_error_shown = False  # 읽기 실패 메시지를 이미 보여줬는지

        # 출발 보정
        self.boost_until = None  # 이 시각까지 출력을 올림 (None = 보정 없음)

        self.stop_motor()

    # ======================================
    # 6. 상태 전이
    # ======================================

    def set_state(self, new_state):

        if new_state == self.state:
            return

        log(f"[STATE] {self.state} -> {new_state}", detail=True)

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

        log(f"[STALL -> {self.action}]", detail=True)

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

        log(f"[STOP] {reason}")

        self.emit("STOPPED", reason=reason)

    # ======================================
    # 9. 라인트레이싱 시작
    # ======================================

    def start_follow(self, keep_direction=False):

        self.line_lost_since = None
        self.junction_since = None
        self.line_seen = False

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

                log("[JUNCTION READY]", detail=True)

        else:

            self.rearm_since = None

    # ======================================
    # 11. 라인트레이싱 상태 머신 (DRIVE / STEER)
    # ======================================

    def follow_step(self, value, now):

        if value != 0:
            self.line_seen = True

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
            log("[LINE RECOVERED]", detail=True)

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

        # 정체 감지 시 짧게 밀어주기 (라인 놓침 탐색 중에는 KICK_ON_LINE_LOST 일 때만)
        if value == 0 and not KICK_ON_LINE_LOST:
            self.reset_stall()
        elif self.run_kick(value, now):
            return

        # IR=0 : 라인 놓침
        if value == 0:
            self.handle_line_lost(now)
            return

        if self.line_lost_since is not None:
            log("[LINE RECOVERED]", detail=True)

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
            log("[LINE LOST]", detail=True)

        elapsed = now - self.line_lost_since

        # 1단계: 짧은 공백 -> 이전 조향 그대로
        if elapsed < LINE_GAP_HOLD_TIME:

            self.action = "GAP_HOLD"
            self.apply_steer(self.line_dir, self.steer_level)
            return

        # 2단계: 라인을 본 뒤 놓쳤으면 멈추고 살짝 후진 (2-2. 참고)
        if self.line_seen and (BACKUP_ENABLE or SWEEP_ENABLE):
            self.start_recover(now, "주행 중 라인 놓침")
            return

        # 3단계: 출발할 때부터 라인이 없던 경우 -> 마지막 방향으로 앞으로 가며 탐색 (자동 정지 없음)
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

    # --------------------------------------
    # 라인 놓침 -> 멈추고 살짝 후진 (BACKUP)
    # --------------------------------------

    def start_recover(self, now, reason):
        """라인 놓침 복구 시작: 후진 (BACKUP_ENABLE) 또는 제자리 탐색 (SWEEP_ENABLE)"""

        # 다시 잡은 지 얼마 안 돼서 또 놓치면 횟수 누적, 오래 잘 갔으면 처음부터
        if now - self.recover_done_at > RECOVER_RESET_TIME:
            self.recover_repeat = 0

        self.recover_repeat += 1

        if self.recover_repeat > RECOVER_MAX_REPEAT:
            log(f"[라인 놓침] 다시 잡았다 놓치기를 {RECOVER_MAX_REPEAT}번 넘게 반복 -> 정지 (라인 위에 놓고 w)")
            self.stop_all("LINE_NOT_FOUND")
            return

        self.recover_reason = reason
        self.backup_dir = self.line_dir

        # 이번 놓침의 첫 번째면 재시도 기준 방향을 정함
        if self.recover_repeat == 1:

            if self.line_dir != 0:
                self.retry_base = self.line_dir
                base_why = "놓치기 직전 라인이 보인 쪽"
            elif now - self.last_turn_at < RETRY_TURN_AFTER_TURN and self.last_turn_sign != 0:
                self.retry_base = self.last_turn_sign
                base_why = "방금 교차로에서 돈 방향"
            else:
                self.retry_base = -1
                base_why = "모름 -> 왼쪽"

            log(f"[라인 놓침] 재시도 기준 방향: {'왼쪽' if self.retry_base < 0 else '오른쪽'} ({base_why})", detail=True)

        if BACKUP_ENABLE:
            self.start_backup(now)
        else:
            self.start_sweep(self.line_dir, now, reason)

    def start_backup(self, now):

        self.stop_motor()
        self.line_lost_since = None
        self.backup_started = now

        self.action = "BACKUP"
        self.set_state(ST_BACKUP)

        log(f"[라인 놓침] {self.recover_reason} -> 멈추고 후진 ({self.recover_repeat}번째)")

        self.start_boost()
        self.move_sides(-BACKUP_SPEED, -BACKUP_SPEED)

    def backup_step(self, ir, now):

        elapsed = now - self.backup_started

        # 라인 (또는 교차로 검은 영역) 이 센서에 들어옴 -> 멈추고 방향을 조금 바꾼 뒤 다시 전진
        if ir != 0:

            self.stop_motor()

            k = self.recover_repeat
            self.retry_dir = self.retry_base if k % 2 == 1 else -self.retry_base
            self.retry_time = RETRY_TURN_TIME * k
            self.retry_found_ir = ir

            log(
                f"[라인 놓침] 후진 {elapsed:.2f}초 만에 찾음 / 센서 {ir}"
                f" -> {'왼쪽' if self.retry_dir < 0 else '오른쪽'}으로 {self.retry_time:.2f}초 돌고 다시 전진"
            )

            self.retry_started = now
            self.retry_moving = True
            self.action = "RETRY_LEFT" if self.retry_dir < 0 else "RETRY_RIGHT"
            self.set_state(ST_RETRY_TURN)

            if self.retry_dir < 0:
                self.move_sides(-ALIGN_PULSE_SPEED, ALIGN_PULSE_SPEED)
            else:
                self.move_sides(ALIGN_PULSE_SPEED, -ALIGN_PULSE_SPEED)
            return

        if elapsed < BACKUP_MAX_TIME:
            return

        self.stop_motor()

        if SWEEP_ENABLE:
            self.start_sweep(self.backup_dir, now, self.recover_reason + " + 후진으로 못 찾음")
            return

        log(f"[라인 놓침] {BACKUP_MAX_TIME:g}초 후진해도 라인 없음 -> 정지 (라인 위에 놓고 w)")
        self.stop_all("LINE_NOT_FOUND")

    def retry_step(self, ir, now):
        """후진 후 제자리에서 retry_time 만큼 돌고, 멈춰서 잠깐 기다린 뒤 다시 전진 라인트레이싱"""

        if self.retry_moving:

            if now - self.retry_started >= self.retry_time:
                self.stop_motor()
                self.retry_moving = False
                self.retry_started = now
                self.action = "RETRY_WAIT"

            return

        if now - self.retry_started < ALIGN_PULSE_WAIT:
            return

        self.recover_done_at = now

        # 돈 방향을 조향 방향으로 넘김 (전진하다 IR=0 / 5 면 이 방향으로 꺾음)
        self.line_dir = self.retry_dir
        self.steer_level = LV_SOFT

        self.start_follow(keep_direction=True)
        self.line_seen = True
        self.start_boost()
        self.follow_step(ir, now)

    # --------------------------------------
    # (선택) 제자리 좌우 탐색 (SEARCH)
    # --------------------------------------

    def start_sweep(self, first_dir, now, reason):
        """멈추고 제자리에서 좌우로 돌며 라인 탐색 시작. first_dir 쪽 먼저 (0 이면 왼쪽)"""

        d = 1 if first_dir > 0 else -1
        small, wide = SWEEP_SMALL_TIME, SWEEP_WIDE_TIME

        # 각 단계가 끝난 위치: +small -> -small -> +wide -> -wide -> 가운데
        self.sweep_phases = [
            (d, small),
            (-d, small * 2),
            (d, small + wide),
            (-d, wide * 2),
            (d, wide),
        ]
        self.sweep_index = 0
        self.sweep_started = now
        self.sweep_seen_at = None
        self.sweep_reason = reason
        self.line_lost_since = None

        self.set_state(ST_SEARCH)

        log(
            f"[라인 탐색] {reason} -> 멈추고 제자리 탐색"
            f" ({'왼쪽' if d < 0 else '오른쪽'} 먼저)"
        )

        self.begin_sweep_phase(now)

    def begin_sweep_phase(self, now):

        d, duration = self.sweep_phases[self.sweep_index]

        self.sweep_dir = d
        self.sweep_phase_started = now
        self.sweep_phase_time = duration

        self.action = "SWEEP_LEFT" if d < 0 else "SWEEP_RIGHT"

        if d < 0:
            self.move_sides(-SWEEP_SPEED, SWEEP_SPEED)
        else:
            self.move_sides(SWEEP_SPEED, -SWEEP_SPEED)

    def search_step(self, ir, now):

        side = direction_from_ir(ir) if ir in (1, 3, 4, 6) else None
        d = self.sweep_dir
        # 왼쪽으로 돌면 라인은 왼쪽 센서(4) -> 가운데(2) -> 오른쪽(1) 순서로 지나감 (오른쪽은 반대)

        # 가운데 / 교차로 검은 영역 / 101 -> 찾음
        if ir in (2, 5, 7):
            self.finish_sweep(ir, now)
            return

        # 반대쪽 센서에 보임 -> 가운데를 지나쳤거나 반대편에서 들어옴. 바로 라인트레이싱에 맡김
        if side is not None and side == -d:
            self.finish_sweep(ir, now)
            return

        # 도는 방향 쪽 센서에 보임 -> 가운데까지 조금 더 돎
        if side == d:

            if self.sweep_seen_at is None:
                self.sweep_seen_at = now

            if now - self.sweep_seen_at >= SWEEP_CENTER_TIME:
                self.finish_sweep(ir, now)

            return

        # IR == 0
        if self.sweep_seen_at is not None:

            # 옆에 보였다가 사라짐 -> 잠깐 더 돌아보고, 그래도 없으면 그 방향을 기억하고 넘김
            if now - self.sweep_seen_at >= SWEEP_CENTER_TIME:
                self.finish_sweep(ir, now)

            return

        if now - self.sweep_phase_started < self.sweep_phase_time:
            return

        self.sweep_index += 1

        if self.sweep_index >= len(self.sweep_phases):
            log(f"[라인 탐색] {now - self.sweep_started:.2f}초 동안 좌우로 찾았지만 라인 없음 -> 정지 (라인 위에 놓고 w)")
            self.stop_all("LINE_NOT_FOUND")
            return

        self.begin_sweep_phase(now)

    def finish_sweep(self, ir, now):
        """라인 찾음 -> 라인트레이싱 재개"""

        self.stop_motor()

        log(f"[라인 탐색] 찾음 {now - self.sweep_started:.2f}초 / 센서 {ir} ({self.sweep_reason})")

        # 라인이 마지막으로 보인 쪽을 조향 방향으로 넘김 (IR=5 / 0 이면 이 방향으로 계속)
        self.line_dir = self.sweep_dir
        self.steer_level = LV_HARD

        self.recover_done_at = now

        self.start_follow(keep_direction=True)
        self.line_seen = True
        # 다음에 또 놓치면 다시 복구 (RECOVER_MAX_REPEAT 까지)

        self.follow_step(ir, now)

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
            log("[JUNCTION CHECK] (REVERSE)", detail=True)
        else:
            log("[JUNCTION CHECK]", detail=True)

    def verify_junction(self, value, now):

        self.stop_motor()

        if value == 7:

            if now - self.junction_since >= JUNCTION_CONFIRM_TIME:

                self.junction_armed = False
                self.rearm_since = None
                self.junction_since = None

                log("[JUNCTION CONFIRMED]", detail=True)

                self.start_approach()

            return

        # 교차로 오인식 -> 라인트레이싱 복귀
        self.junction_since = None

        log("[FALSE JUNCTION]", detail=True)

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

        self.turn_direction = direction
        self.turn_sign = -1 if direction == "LEFT" else 1
        self.turn_new_line = False
        self.turn_passed = False
        self.turn_last_side = None
        self.turn_elapsed = 0.0
        self.turn_end = ""
        self.align_result = ""
        self.align_seen = False

        self.action = "TURN_" + direction
        self.set_state(ST_J_TURN)

        self.move_sides(left, right)

    def turn_step(self, now):

        elapsed = now - self.turn_started
        ir = self.ir
        side = direction_from_ir(ir) if ir in (1, 3, 4, 6) else None

        # ---------- 새 라인 추적 ----------
        if side is not None:

            self.turn_last_side = side

            if (
                side == self.turn_sign
                and elapsed >= self.turn_duration * TURN_DETECT_START_RATIO
            ):
                self.turn_new_line = True
                # 회전 방향 쪽에서 들어오는 새 라인

            elif side == -self.turn_sign and self.turn_new_line:
                self.turn_passed = True
                # 새 라인을 본 뒤 반대쪽에 보임 = 가운데를 지나침

        if ir == 2 and self.turn_new_line:
            self.turn_passed = True

        # ---------- 일찍 멈춤 ----------
        if (
            TURN_EARLY_STOP_ENABLE
            and self.turn_new_line
            and elapsed >= self.turn_duration * TURN_EARLY_STOP_RATIO
            and (ir == 2 or side == -self.turn_sign)
        ):
            self.finish_turn_motion(now, "EARLY_CENTER" if ir == 2 else "EARLY_PASSED")
            return

        if elapsed < self.turn_duration:
            return

        self.finish_turn_motion(now, "TIME")

    def finish_turn_motion(self, now, reason):

        self.stop_motor()

        self.turn_elapsed = now - self.turn_started
        self.turn_end = reason

        self.action = "TURN_FINISHED"
        self.set_state(ST_J_SETTLE)

        self.settle_started = now

    # ======================================
    # 15. 회전 후 안정화 -> 맞추기
    # ======================================

    def settle_step(self, now):

        self.stop_motor()

        if now - self.settle_started >= TURN_SETTLE_TIME:

            self.start_align(now)

    def start_align(self, now):
        """회전 후 라인이 가운데가 아니면 천천히 제자리 회전해서 맞춤"""

        ir = self.ir

        if not ALIGN_ENABLE:
            self.align_result = "끔"
            self.finish_turn()
            return

        if ir == 2:
            self.align_result = "필요 없음 (라인 가운데)"
            self.finish_turn()
            return

        if ir == 7:
            self.align_result = "못 함 (센서가 검은 영역 위)"
            self.finish_turn()
            return

        side = direction_from_ir(ir) if ir in (1, 3, 4, 6) else None
        old_line = side is not None and side == -self.turn_sign and not self.turn_new_line

        if ALIGN_MODE == "pulse" and ir in (3, 6) and not old_line:
            self.align_result = f"필요 없음 (센서 {ir} 가운데 근처)"
            self.finish_turn()
            return

        if old_line:

            # 회전 방향 반대쪽에 라인이 보이는데 회전 중에 새 라인을 본 적이 없음
            # = 덜 돌아서 원래 직진 라인(옛 라인)이 보이는 것 -> 회전 방향으로 더 돎
            # (예전에는 '너무 돎'으로 보고 되돌아가서 옛 라인에 맞춤 -> 엉뚱한 방향으로 출발)
            self.align_sign = self.turn_sign
            self.align_seen = False
            what = "덜 돎 (옛 라인이 반대쪽에 보임)"

        elif side is not None:

            self.align_sign = side
            # 라인이 보이는 쪽으로 돎
            self.align_seen = True
            what = "덜 돎" if side == self.turn_sign else "너무 돎"

        elif self.turn_passed:

            self.align_sign = -self.turn_sign
            self.align_seen = False
            what = "너무 돎 (라인 안 보임, 회전 중 지나침)"

        else:

            self.align_sign = self.turn_sign
            self.align_seen = False
            what = "덜 돎 (라인 안 보임, 회전 중 못 봄)"

        self.align_started = now
        self.align_result = (
            what
            + " -> "
            + ("왼쪽" if self.align_sign < 0 else "오른쪽")
            + "으로 맞추기"
        )

        self.action = "ALIGN_LEFT" if self.align_sign < 0 else "ALIGN_RIGHT"
        self.set_state(ST_J_ALIGN)

        if ALIGN_MODE == "pulse":
            self.align_pulses = 0
            self.align_result += " :"
            near = side is not None and side == self.align_sign
            self.start_align_pulse(now, near)
            return

        if self.align_sign < 0:
            self.move_sides(-ALIGN_SPEED, ALIGN_SPEED)
        else:
            self.move_sides(ALIGN_SPEED, -ALIGN_SPEED)

    # ---------- pulse 방식: 조금 돌고 멈춰서 확인 ----------

    def start_align_pulse(self, now, near):

        self.align_pulses += 1
        self.align_moving = True
        self.align_phase_started = now
        self.align_pulse_len = ALIGN_PULSE_NEAR_TIME if near else ALIGN_PULSE_TIME

        self.align_result += f" {'좌' if self.align_sign < 0 else '우'}{self.align_pulse_len:g}"
        self.action = "ALIGN_LEFT" if self.align_sign < 0 else "ALIGN_RIGHT"

        if self.align_sign < 0:
            self.move_sides(-ALIGN_PULSE_SPEED, ALIGN_PULSE_SPEED)
        else:
            self.move_sides(ALIGN_PULSE_SPEED, -ALIGN_PULSE_SPEED)

    def align_pulse_step(self, ir, now):

        side = direction_from_ir(ir) if ir in (1, 3, 4, 6) else None

        if side is not None:
            self.turn_last_side = side

        # 도는 중: 정해진 시간만큼 돌고 멈춤 (도는 중에 가운데(2)가 보이면 바로 멈춤)
        if self.align_moving:

            if ir == 2 or now - self.align_phase_started >= self.align_pulse_len:
                self.stop_motor()
                self.align_moving = False
                self.align_phase_started = now
                self.action = "ALIGN_CHECK"

            return

        # 멈춘 뒤 관성이 멈출 때까지 기다림
        if now - self.align_phase_started < ALIGN_PULSE_WAIT:
            return

        approach = self.align_sign
        # 도는 쪽 센서 = 라인이 들어오는 쪽 (오른쪽으로 돌면 001 -> 010 -> 100 순서)

        # 011 / 110 인데 아직 새 라인을 못 봤고 회전 반대쪽 = 옛 라인 / 검은 영역 가장자리 -> 같은 방향으로 계속
        if ir in (3, 6) and side == -approach and not self.align_seen:

            if self.align_pulses >= ALIGN_PULSE_MAX:
                self.align_result += f" -> {ALIGN_PULSE_MAX}번 돌아도 가운데 못 맞춤, 탈출"
                self.finish_turn()
                return

            self.start_align_pulse(now, near=False)
            return

        # 가운데 근처 -> 끝 (조금 틀어진 건 라인트레이싱 조향이 맞춤)
        if ir in (2, 3, 6):
            self.align_result += f" -> 센서 {ir} 가운데 근처, 전진"
            self.finish_turn()
            return

        # 검은 영역 / 101 -> 판단 불가, 탈출
        if ir in (5, 7):
            self.align_result += f" -> 센서 {ir} 판단 불가, 탈출"
            self.finish_turn()
            return

        if self.align_pulses >= ALIGN_PULSE_MAX:
            self.align_result += f" -> {ALIGN_PULSE_MAX}번 돌아도 가운데 못 맞춤, 탈출"
            self.finish_turn()
            return

        if side == approach:
            # 도는 쪽 옆 센서에 라인 -> 가까움. 같은 방향으로 짧게
            self.align_seen = True
            self.start_align_pulse(now, near=True)
            return

        if side == -approach:

            if self.align_seen:
                # 가까이 있던 라인이 반대쪽으로 넘어감 = 지나침 -> 반대로 짧게
                self.align_sign = -self.align_sign
                self.start_align_pulse(now, near=True)
                return

            # 아직 새 라인을 본 적 없는데 반대쪽에 보임 = 옛 라인 -> 같은 방향으로 계속
            self.start_align_pulse(now, near=False)
            return

        # 000
        if self.align_seen:
            # 옆 센서에 보였던 라인이 안 보임 = 옆 센서와 가운데 센서 사이 틈에 있음
            # (회전 중 센서가 4 -> 0 -> 2 처럼 바뀌는 경우) -> 같은 방향으로 짧게
            self.start_align_pulse(now, near=True)
            return

        # 라인이 아직 안 옴 -> 같은 방향으로 0.1초 더
        self.start_align_pulse(now, near=False)

    def align_step(self, ir, now):

        if ALIGN_MODE == "pulse":
            self.align_pulse_step(ir, now)
            return

        elapsed = now - self.align_started
        side = direction_from_ir(ir) if ir in (1, 3, 4, 6) else None

        if side is not None:
            self.turn_last_side = side

        # 왼쪽으로 돌면 라인은 센서 기준 왼쪽(4) -> 가운데 -> 오른쪽(1) 으로 지나감 (오른쪽은 반대)
        approach = self.align_sign

        if ir == 2:
            self.stop_motor()
            self.align_result += f" -> 가운데 ({elapsed:.2f}초)"
            self.finish_turn()
            return

        if side == approach:
            self.align_seen = True

        elif side == -approach and self.align_seen:
            self.stop_motor()
            self.align_result += f" -> 가운데 지나침 ({elapsed:.2f}초)"
            self.finish_turn()
            return

        if elapsed >= ALIGN_MAX_TIME:
            self.stop_motor()
            self.align_result += f" -> {ALIGN_MAX_TIME:g}초 안에 못 찾음"
            self.finish_turn()

    def finish_turn(self):
        """회전 + 맞추기 끝. 터미널에 한 줄 요약 후 탈출 (turn_test 에서는 교차로 대기)"""

        self.stop_motor()

        self.last_turn_sign = self.turn_sign
        self.last_turn_at = time.monotonic()

        name = "좌" if self.turn_direction == "LEFT" else "우"
        end = {
            "TIME": "시간 끝",
            "EARLY_CENTER": "새 라인 가운데에서 일찍 멈춤",
            "EARLY_PASSED": "새 라인 지나쳐서 일찍 멈춤",
        }.get(self.turn_end, self.turn_end)

        log(
            f"[회전] {name} {self.turn_elapsed:.2f}초 ({end}) / 맞추기: {self.align_result}"
        )

        if self.hold_after_turn:
            self.action = "TURN_DONE_HOLD"
            self.set_state(ST_J_HOLD)
            return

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
        self.exit_last_direction = self.turn_last_side if after_turn else None

        # 회전 / 맞추기가 새 라인 위에서 끝났으면 무조건 직진 없이 바로 라인트레이싱
        # (차 방향이 라인과 조금 틀어져 있어도 조향으로 따라감. 직진하면 그 사이에 라인을 벗어남)
        self.exit_min_forward = EXIT_MIN_FORWARD_TIME

        if (
            after_turn
            and self.ir in (1, 2, 3, 4, 6)
            and (self.turn_new_line or self.align_seen)
        ):
            self.exit_min_forward = 0.0
            log(f"[교차로 탈출] 새 라인 위 (센서 {self.ir}) -> 바로 라인트레이싱", detail=True)
        # 회전 후 탈출이면 회전 / 맞추기에서 마지막으로 본 라인 방향을 탐색 방향으로 이어받음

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

            if elapsed >= self.exit_min_forward:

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
        log("[교차로 탈출] 정해진 시간 안에 라인 못 찾음")

        if self.exit_last_direction is not None:
            self.line_dir = self.exit_last_direction
        else:
            self.line_dir = 0

        self.steer_level = LV_SEARCH if self.line_dir != 0 else LV_NONE

        # 라인이 안 보이면 더 나가지 말고 후진해서 다시 찾음 (2-2. 참고)
        if value == 0 and (BACKUP_ENABLE or SWEEP_ENABLE):
            self.start_recover(now, "교차로 탈출 후 라인 없음")
            return

        self.start_follow(keep_direction=True)
        self.follow_step(value, now)

    # ======================================
    # 18. 교차로 탈출 성공
    # ======================================

    def complete_exit(self, value, now):

        log(f"[EXIT LINE FOUND] {value}", detail=True)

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
                log("[REVERSE LINE LOST]", detail=True)

            if now - self.line_lost_since >= REVERSE_LOST_STOP_TIME:
                self.stop_all("REVERSE_LINE_LOST")
                return

            # 짧은 공백 -> 직전 출력 유지
            self.set_state(ST_R_STEER)
            self.action = "R_GAP_HOLD"
            self.apply_reverse_steer(self.line_dir, self.steer_level)
            return

        if self.line_lost_since is not None:
            log("[REVERSE LINE RECOVERED]", detail=True)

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

                    log(f"[REVERSE EXIT LINE FOUND] {value}", detail=True)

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

            log("[교차로 대기] w=직진  x=후진  a=좌회전  d=우회전")
            self.emit("HOLD")
            # 할 일이 없어 교차로에서 대기 (상태 보고는 STOP)
            return

        print(f"[NET] 교차로 {node} (#{index}) -> {cmd}", flush=True)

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

            print(f"[NET] 형식 오류 ({error}): {raw[:80]!r}", flush=True)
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
            f"[NET] 경로 {pid} 수락: start={start} -> {result}"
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
        if self.state in (ST_J_TURN, ST_J_SETTLE, ST_J_ALIGN, ST_J_EXIT, ST_R_EXIT):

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
        if self.state in FOLLOW_STATES + (ST_J_VERIFY, ST_J_APPROACH, ST_BACKUP, ST_RETRY_TURN, ST_SEARCH):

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

        if self.state in (ST_J_TURN, ST_J_SETTLE, ST_J_ALIGN, ST_J_EXIT, ST_R_EXIT):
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
    # 18-4. 배터리 전압 -> 출력 배율
    # ======================================

    def set_power_from_voltage(self, volt, announce=True):
        """전압으로 배율 계산해서 적용"""

        scale = clamp(POWER_REF_VOLTAGE / volt, POWER_SCALE_MIN, POWER_SCALE_MAX)
        scale = round(scale, 2)

        apply_power_scale(scale)

        self.power_scale = scale
        self.scale_volt = volt
        self.battery_v = volt

        if announce:
            log(
                f"[BATTERY] {volt:.2f}V -> 출력 x{scale:.2f} (기준 {POWER_REF_VOLTAGE}V)"
                f" | 직진 {FORWARD_SPEED} / 회전 {JUNCTION_TURN_SPEED}"
            )

    def read_battery_once(self):
        """전압 1번 읽기. 실패하거나 범위 밖이면 None"""

        try:
            volt = self.battery.read_voltage()
        except Exception as e:
            if not self.battery_error_shown:
                log(
                    f"[BATTERY] 전압 읽기 실패 ({e}) -> 배율 x{self.power_scale:.2f} 유지"
                )
                self.battery_error_shown = True
            return None

        if not BATTERY_VALID_MIN <= volt <= BATTERY_VALID_MAX:
            log_file(f"[BATTERY] {volt:.2f}V 는 측정 오류로 보고 무시")
            return None

        return volt

    def measure_battery_startup(self):
        """
        시작할 때 1번. BATTERY_STARTUP_TIME 동안 기다리며 여러 번 재서 중간값으로 배율을 정함
        (켜지는 순간에는 파이가 바빠서 전압이 처져 보이므로 바로 재지 않음)
        """

        if not BATTERY_CHECK_ENABLE or self.battery is None:
            return

        values = []
        end = time.monotonic() + BATTERY_STARTUP_TIME

        while True:

            volt = self.read_battery_once()

            if volt is not None:
                values.append(volt)

            if time.monotonic() >= end:
                break

            time.sleep(0.05)

        if not values:
            log("[BATTERY] 믿을 수 있는 전압값이 없음 -> 출력 x1.00 (적힌 값 그대로)")
            return

        volt = round(statistics.median(values), 2)

        log_file(
            f"[BATTERY] 시작 측정 {len(values)}번: 최소 {min(values):.2f}V"
            f" / 최대 {max(values):.2f}V / 중간값 {volt:.2f}V"
        )

        self.set_power_from_voltage(volt, announce=False)
        # 시작할 때는 main 에서 맨 처음에 크게 표시

    def track_battery(self, now):
        """
        매 주기 호출. 모터가 멈춘 상태(STOP / J_HOLD)에서만 전압을 모으고,
        멈춘 뒤 BATTERY_WINDOW 개가 모이면 중간값으로 판단.
        지금 배율을 정한 전압과 BATTERY_DEADBAND 이상 차이 날 때만 배율을 바꿈
        """

        if not BATTERY_CHECK_ENABLE or self.battery is None:
            return

        if self.state not in BATTERY_MEASURE_STATES:
            self.battery_samples.clear()
            # 달리는 중에는 재지 않고, 멈춘 순간부터 다시 모음
            return

        if now < self.battery_next:
            return

        self.battery_next = now + BATTERY_SAMPLE_INTERVAL

        volt = self.read_battery_once()

        if volt is None:
            return

        self.battery_samples.append(volt)

        if len(self.battery_samples) < BATTERY_WINDOW:
            return

        volt = round(statistics.median(self.battery_samples), 2)
        self.battery_v = volt

        if (
            self.scale_volt is not None
            and abs(volt - self.scale_volt) < BATTERY_DEADBAND
        ):
            return
            # 측정 오차 범위 안 -> 배율 그대로

        self.set_power_from_voltage(volt, announce=True)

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
                    log("[START WITH IR=0]", detail=True)

                elif self.ir == 7:
                    log("[START ON JUNCTION]", detail=True)

            elif key == "x":

                self.junction_armed = True
                self.rearm_since = None

                self.start_reverse()
                self.start_boost()

                if self.ir == 0:
                    log("[REVERSE START WITH IR=0]", detail=True)

                elif self.ir == 7:
                    log("[REVERSE START ON JUNCTION]", detail=True)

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
        """
        상태 줄 출력.
          로그 파일 : LOG_FILE_INTERVAL 마다 예전 형식 (RAW / IR / STATE / ... / MOTOR)
          터미널    : STATUS_PRINT 설정대로 짧은 형식
        """

        if self.last_motor is None:
            motor_text = "None"
        else:
            fl, fr, rl, rr = self.last_motor
            motor_text = f"F({fl},{fr}) R({rl},{rr})"

        # ---------- 로그 파일 ----------
        if LOG_FH is not None and now - self.last_file_status >= LOG_FILE_INTERVAL:

            self.last_file_status = now

            log_file(
                f"RAW={self.raw} | "
                f"IR={self.ir} | "
                f"STATE={self.state:<10} | "
                f"ACTION={self.action:<20} | "
                f"DIR={self.line_dir:>2} | "
                f"GAIN={self.steer_gain:.2f} | "
                f"PWR=x{self.power_scale:.2f} | "
                f"MOTOR={motor_text}"
            )

        # ---------- 터미널 ----------
        if STATUS_PRINT == "off":
            return

        if now - self.last_print < PRINT_INTERVAL:
            return

        key = (self.state, self.ir, self.action)

        if STATUS_PRINT == "change" and key == self.last_status:
            return

        self.last_status = key
        self.last_print = now

        print(
            f"{self.state:<10} IR={self.ir} {self.action:<20} {motor_text}", flush=True
        )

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


def main():

    car = None
    link = None
    fd = None
    old_settings = None

    log_path = open_log_file()

    try:

        car = Car()

        # 배터리 전압 재서 출력 세트 고르기 (모터 정지 상태)
        if BATTERY_CHECK_ENABLE:

            try:
                car.battery = BatteryMonitor()
            except Exception as e:
                print(
                    f"[BATTERY] ADC 연결 실패 ({e}) -> 적힌 출력 그대로 (x1.00) 주행",
                    flush=True,
                )

            car.measure_battery_startup()

        # 맨 처음: 배터리 전압
        log("====================================")
        if car.battery_v is not None:
            log(
                f" 배터리 {car.battery_v:.2f}V ({BATTERY_STARTUP_TIME:g}초 중간값)  ->  출력 x{car.power_scale:.2f}"
                f"  (기준 {POWER_REF_VOLTAGE}V)"
            )
        else:
            log(f" 배터리 측정 안 됨  ->  출력 x{car.power_scale:.2f}")
        log(
            f" 직진 {FORWARD_SPEED} / 교차로 회전 {JUNCTION_TURN_SPEED} / 후진 {REVERSE_SPEED}"
        )
        log("====================================")

        if NET_ENABLE:
            link = ControlLink()
            car.link = link

        if sys.stdin.isatty():

            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)

            tty.setcbreak(fd)

        # 전체 설정값은 LOG_DETAIL 일 때만
        log("Steer profile (Fin,Fout,Rin,Rout):", detail=True)
        for lv, prof in STEER_PROFILE.items():
            log(f"  {lv:<7} {prof}", detail=True)
        log(
            f"Front inner min: {FRONT_INNER_MIN} / Rear min: {REAR_MIN_SPEED}",
            detail=True,
        )
        log(
            f"Kick: {KICK_ENABLE} {KICK_PROFILE} after {STALL_DETECT_TIME}s",
            detail=True,
        )
        log(
            f"Start boost: {START_BOOST_ENABLE} {START_BOOST_SPEED} for {START_BOOST_TIME}s",
            detail=True,
        )
        log(
            f"Steer decay: {STEER_DECAY_ENABLE} | {STEER_DECAY_TIME}s -> floor {STEER_DECAY_FLOOR}",
            detail=True,
        )
        log(f" 회전: 좌 {LEFT_90_TIME}초 / 우 {RIGHT_90_TIME}초 / 전진 보정 {JUNCTION_TURN_FORWARD_BIAS}"
            f" / 진입 {JUNCTION_APPROACH_TIME}초")
        if ALIGN_MODE == "pulse":
            log(f" 회전 후 맞추기: {ALIGN_PULSE_TIME}초씩 (가까우면 {ALIGN_PULSE_NEAR_TIME}초) 돌고 멈춰서 확인,"
                f" 출력 {ALIGN_PULSE_SPEED}, 최대 {ALIGN_PULSE_MAX}번")
        else:
            log(f" 회전 후 맞추기: 출력 {ALIGN_SPEED}로 천천히, 최대 {ALIGN_MAX_TIME}초")
        recover = []
        if BACKUP_ENABLE:
            recover.append(f"{LINE_GAP_HOLD_TIME}초 뒤 후진 (출력 {BACKUP_SPEED}, 최대 {BACKUP_MAX_TIME}초)"
                           f" -> 찾으면 {RETRY_TURN_TIME}초씩 방향 바꿔 재시도 (최대 {RECOVER_MAX_REPEAT}번)")
        if SWEEP_ENABLE:
            recover.append(f"제자리 탐색 (출력 {SWEEP_SPEED})")
        log(" 라인 놓치면: " + (" -> ".join(recover) if recover else "앞으로 가며 탐색 (예전 방식)"))
        # 어떤 설정으로 돌렸는지 터미널과 로그에 항상 남김
        log(f"Reverse steer: {REVERSE_STEER_PROFILE}", detail=True)

        log(" w=출발/직진  x=후진  a=좌회전  d=우회전  s=정지  q=종료")
        if log_path:
            log(f" 로그 파일: {log_path}")
        if NET_ENABLE:
            log(
                f" 관제 MQTT {MQTT_BROKER_IP}:{MQTT_PORT} (agv/{AGV_ID}/...)"
                "  S=직진 L=좌 R=우 P=정지 B=후진"
            )
        log("====================================")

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

                    log_file(f"[KEY] {key!r}")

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

            # 멈춰 있을 때(STOP / J_HOLD)만 배터리 측정 (달리는 중에는 배율을 바꾸지 않음)
            car.track_battery(now)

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

            elif state == ST_J_ALIGN:
                car.align_step(car.ir, now)

            elif state == ST_J_EXIT:
                car.exit_step(car.ir, now)

            elif state in REVERSE_STATES:
                car.reverse_step(car.ir, now)

            elif state == ST_R_EXIT:
                car.reverse_exit_step(car.ir, now)

            elif state == ST_BACKUP:
                car.backup_step(car.ir, now)

            elif state == ST_RETRY_TURN:
                car.retry_step(car.ir, now)

            elif state == ST_SEARCH:
                car.search_step(car.ir, now)

            # STOP / J_HOLD 는 정지 유지

            car.heartbeat(now)
            # 상태 보고 (0.5초마다 + MOVING/STOP 이 바뀌는 순간)

            car.print_status(now)

            time.sleep(SENSOR_INTERVAL)

    except KeyboardInterrupt:

        log("[INTERRUPTED]")

    except Exception:

        traceback.print_exc()

        if LOG_FH is not None:
            traceback.print_exc(file=LOG_FH)

    finally:

        if car is not None:
            car.close()

        if link is not None:
            link.close()

        if fd is not None and old_settings is not None:

            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

        log("[MOTORS STOPPED]")

        if log_path:
            print(f"로그 저장됨: {log_path}", flush=True)

        close_log_file()


if __name__ == "__main__":
    main()
