"""
모듈이름: car_control_mqtt.py
역할:
    파이카(AGV) 이동 로직. 라인트레이싱, 교차로 진입·회전·탈출, 후진, 전방 비상정지를 담당한다.
    관제 통신(MQTT 규약 v0.7)은 control_mqtt, 경로 실행 판단은 route_exec가 맡고
    이 파일은 훅 2곳(메인 루프의 route_exec.tick, 교차로 중심 도착 시 route_exec.on_junction)만 둔다.
    전방 안전 감시(카메라 + ONNX)는 상시 실행되는 별도 프로세스 live_cam.py가 담당하고,
    이 프로세스는 로컬 소켓(safety_link.RemoteSafety)으로 받은 결과로 비상정지(estop_active)를 결정한다.
    감시 결과가 1초 넘게 끊기면 전방 장애물과 같이 전진을 막는다 (후진은 허용).
주요구성:
    - [상수구역 0~3-3] : 상태 이름, 주행·교차로·후진 출력, 관제 통신, 비상정지 설정
    - 보조 함수         : 센서 보정/분류, 출력 제한
    - Car               : 상태 머신 + 모터 출력 + 전방 비상정지(타이머 동결 후 이어서 진행)
    - main()            : 센서 -> 키보드 -> route_exec.tick -> 비상정지 -> 상태별 실행 루프
연동모듈:
    - motor.Ordinary_Car, infrared.Infrared : Freenove 하드웨어 라이브러리
    - control_mqtt.cmd_receiver / status_reporter : 명령 수신(agv/control/cmd), 상태 보고(agv/car/status)
    - route_exec : 수락·거부 판단, start_cmd·교차로 행동 실행, 보고 상태(MOVING/STOP)
    - safety_link.RemoteSafety : live_cam.py(상시 전방 감시 프로세스)의 침입 여부 수신, 구동 방향 송신

실행 (pi_car 폴더에서, live_cam.py를 먼저 켜 둔 상태로):
    python3 live_cam.py &                       # 상시 전방 감시 + 웹 8000 (별도 프로세스)
    python3 car_control_mqtt.py                 # 관제 통신 + 전방 비상정지
    python3 car_control_mqtt.py --no-net        # 키보드만 (관제 없이)
    python3 car_control_mqtt.py --no-safety     # 전방 비상정지 끄기 (live_cam.py 없이 테스트)
"""

import argparse
import logging
import select
import sys
import termios
import time
import traceback
import tty

from motor import Ordinary_Car
from infrared import Infrared

import route_exec
from control_mqtt import cmd_receiver, status_reporter
from safety_link import SAFETY_STALE_TIMEOUT, RemoteSafety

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
#  [관제 경로] - MQTT 규약 v0.7 (3-2. 관제 통신 설정 참고)
#    수신·판단은 control_mqtt / route_exec 가 하고, 이 파일은 동작 함수만 제공
#    S = 직진 / L = 좌회전 / R = 우회전 / P = 정지 / B = 후진
#    키보드 조작도 그대로 사용 가능 (수동 테스트용)
#
#  [전방 비상정지] - live_cam.py 전방 감시 프로세스 (3-3. 전방 비상정지 설정 참고)
#    전진 동작 중 장애물이면 모터만 정지(경로 유지), 사라지면 이어서 진행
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
    ST_DRIVE, ST_STEER,
    ST_R_DRIVE, ST_R_STEER,
    ST_J_VERIFY, ST_J_APPROACH, ST_J_TURN, ST_J_SETTLE,
    ST_J_EXIT, ST_R_EXIT,
)
# 관제에 MOVING 으로 보고할 상태. 교차로 확인(0.08초)·안정화(0.1초)의 짧은 정지도
# 교차로 통과 과정이므로 MOVING. J_HOLD(할 일 없이 대기)와 STOP 은 STOP

# 센서값 분류 결과
EV_DRIVE = "DRIVE"
EV_JUNCTION = "JUNCTION"
EV_STEER = "STEER"

# 조향 단계
LV_NONE = "NONE"        # 조향 없음 (직진)
LV_SOFT = "SOFT"        # 약한 조향 (IR 4 / 1)
LV_HARD = "HARD"        # 강한 조향 (IR 6 / 3)
LV_SEARCH = "SEARCH"    # 라인 놓침 (IR 0) 탐색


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
    LV_SOFT:   (150,  750,   150,  650),
    LV_HARD:   (-100,  950,   0,  850),
    LV_SEARCH: (-500,  1000,  0,  900),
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
STALL_DETECT_TIME = 0.50    # 같은 값이 이 시간 이상 지속되면 정체로 판단
KICK_TIME = 0.10            # 킥 지속 시간
KICK_COOLDOWN = 0.40        # 킥 후 재감지 대기
#            앞in  앞out  뒤in  뒤out
KICK_PROFILE = (450, 850,   450,  850)

# 출력 상한 (세트장 크기 고려)
FOLLOW_MAX_SPEED = 1000

# 출력 변화량 제한 (주기당)
#   너무 크면 출력이 급변하면서 바퀴가 헛돌기 쉬움
FRONT_SLEW_STEP = 400
REAR_SLEW_STEP = 300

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
JUNCTION_APPROACH_TIME = 0.25

JUNCTION_TURN_SPEED = 1520
JUNCTION_TURN_FORWARD_BIAS = 150 

LEFT_90_TIME = 0.70

RIGHT_90_TIME = 0.70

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
    LV_SOFT:   (500,   300,   500,   300),   # IR 6 / 3
    LV_HARD:   (650,   150,   650,   150),   # IR 4 / 1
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
# 3-2. 관제 통신 설정 (MQTT 규약 v0.7)
# ==========================================
#
#  관제 -> 차   agv/control/cmd  (QoS 1)
#    {"cmd_type": "PATH", "plan_id": 1764700001, "base_node_seq": 0, "start_cmd": "S",
#     "nodes": ["N2", "N6", "N7", "N8", "N12"], "commands": ["R", "L", "S", "R", "P"],
#     "timestamp": 1764700000.123}
#    {"cmd_type": "STOP"}
#
#  차 -> 관제   agv/car/status   (QoS 1) 0.5초마다 + 내용이 바뀌는 즉시
#    {"state": "MOVING", "passed_node": "N2", "node_seq": 1,
#     "plan_id": 1764700001, "last_reject": null, "timestamp": ...}
#
#  역할 분담
#    수신·검증·중복 거르기·대기칸·리스트 보관 -> control_mqtt.cmd_receiver
#    상태 보고                                 -> control_mqtt.status_reporter
#    수락·거부, start_cmd(R1~R4), 교차로 행동  -> route_exec
#    이 파일: route_exec.tick(car) (메인 루프 매 주기)
#             route_exec.on_junction(car) (교차로 중심에 멈춘 순간, J_HOLD 진입)
#  통신이 끊겨도 차는 세우지 않고 받은 리스트대로 계속 주행 (control_mqtt 가 자동 재접속)

NET_ENABLE = True
# False 로 두면 통신 없이 키보드만으로 주행 테스트 (명령행 --no-net 과 같음)

MQTT_BROKER_IP = cmd_receiver.BROKER_HOST
# 브로커(Mosquitto)가 돌고 있는 관제 Pi 주소 (control_mqtt 설정을 그대로 사용)

MQTT_PORT = cmd_receiver.BROKER_PORT

CMD_STRAIGHT = "S"
CMD_LEFT = "L"
CMD_RIGHT = "R"
CMD_STOP = "P"
CMD_BACK = "B"


# ==========================================
# 3-3. 전방 비상정지 설정 (live_cam.py 전방 감시 프로세스 연동)
# ==========================================
#
#  전방 카메라 사다리꼴에 대상(human / box / forklift)이 디바운싱 후 잡히거나,
#  live_cam.py 의 감시 결과가 SAFETY_STALE_TIMEOUT(1초) 넘게 끊기면
#  should_stop_motor = True. 이때 아래 '전진' 동작 중이면 모터만 즉시 정지한다.
#    - 상태 이름·경로 리스트·진행 위치는 그대로 유지, 관제 보고는 STOP
#    - 멈춘 동안 그 동작의 시간 타이머도 멈추고, 풀리면 남은 시간만큼 이어서 진행
#  제자리 회전(J_TURN / J_SETTLE), 후진(R_*), 교차로 대기(J_HOLD), 정지(STOP)에는 적용하지 않는다.
#  후진으로 도착한 교차로의 위치 맞춤 전진(J_VERIFY / J_APPROACH, junction_reverse)도 제외
#    (짧은 되돌림 동작이라 여기서 막히면 교차로 도착 처리가 안 되어 교착됨)

SAFETY_ENABLE = True
# False 로 두면 전방 비상정지 없이 주행 (명령행 --no-safety 와 같음)

ESTOP_STATES = (ST_DRIVE, ST_STEER, ST_J_VERIFY, ST_J_APPROACH, ST_J_EXIT)

ESTOP_TIMER_FIELDS = (
    "approach_started", "turn_started", "settle_started", "exit_started",
    "exit_line_since", "junction_since", "line_lost_since", "rearm_since",
    "stall_since", "kick_until", "kick_cooldown_until",
)
# 비상정지가 풀릴 때 멈춘 시간만큼 뒤로 미룰 시각 값들 (모두 time.monotonic 기준)


# ==========================================
# 4. 보조 함수
# ==========================================

def correct_ir(value):

    if not REVERSE_SENSOR:
        return value

    return (
        ((value & 1) << 2)
        | (value & 2)
        | ((value & 4) >> 2)
    )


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
        self.last_motor = None

        # 현재 조향 정보
        #   line_dir: -1 왼쪽 / 0 중앙 / 1 오른쪽
        self.line_dir = 0
        self.steer_level = LV_NONE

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
        self.junction_reverse = False   # 후진 중에 교차로를 만났는지
        self.r_exit_crossed = False     # 후진 통과 중 센서가 교차로 가로선을 지났는지

        # 관제 경로 (리스트·진행 위치·node_seq 는 control_mqtt, 판단은 route_exec 가 보관)
        self.stopped_at_junction = False
        # 마지막 정지가 교차로 위였는지 (route_exec 가 L/R 허용 판단에 사용)

        # 전방 비상정지
        self.safety = None
        # safety_link.RemoteSafety (main 에서 연결, None 이면 비상정지 없음)

        self.estop_active = False
        # 비상정지로 모터를 세운 상태인지 (route_exec 가 보고 상태·판단에 사용)

        self.estop_since = None
        # 비상정지 시작 시각 (풀릴 때 타이머를 이만큼 뒤로 미룸)

        self.drive_mode = None
        # 전방 감시에 마지막으로 알린 구동 방향 ("F" / "B")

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

        self.stop_motor()

    # ======================================
    # 6. 상태 전이
    # ======================================

    def set_state(self, new_state):

        if new_state == self.state:
            return

        print(
            f"\n[STATE] {self.state} -> {new_state}",
            flush=True
        )

        self.state = new_state

        self.notify_drive_mode()
        # 후진 상태로 바뀌면 전방 정지 우회, 전진 상태로 돌아오면 전방 감시 재개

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

        if command == self.last_motor:
            return

        fl, fr, rl, rr = command

        self.motor.set_motor_model(fl, rl, fr, rr)

        self.last_motor = command

    def move_sides(self, left, right):
        """좌/우 측면 단위 출력 (교차로 회전, 탈출용)"""

        self.move(left, right, left, right)

    def stop_motor(self):

        self.move(0, 0, 0, 0)

    def drive_wheels(
        self,
        front_left,
        front_right,
        rear_left,
        rear_right,
        rear_floor=0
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

        old = self.last_motor or (0, 0, 0, 0)

        steps = (
            FRONT_SLEW_STEP,
            FRONT_SLEW_STEP,
            REAR_SLEW_STEP,
            REAR_SLEW_STEP,
        )

        fl, fr, rl, rr = (
            step_towards(o, t, s)
            for o, t, s in zip(old, target, steps)
        )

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

            self.drive_wheels(
                speed, speed, speed, speed,
                rear_floor=REAR_MIN_SPEED
            )
            return

        f_in, f_out, r_in, r_out = STEER_PROFILE[level]

        # 안전 하한 적용
        f_in = max(f_in, FRONT_INNER_MIN)
        r_in = max(r_in, REAR_MIN_SPEED)
        r_out = max(r_out, REAR_MIN_SPEED)

        fl, fr, rl, rr = self.map_sides(
            direction,
            (f_in, f_out, r_in, r_out)
        )

        self.drive_wheels(
            fl, fr, rl, rr,
            rear_floor=REAR_MIN_SPEED
        )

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

        print(f"\n[STALL -> {self.action}]", flush=True)

        return True

    # ======================================
    # 8. 전체 정지
    # ======================================

    def stop_all(self, reason="MANUAL_STOP"):

        self.stop_motor()

        if self.state != ST_STOP:
            self.stopped_at_junction = (self.state == ST_J_HOLD)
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

        # 정지해도 경로 리스트와 진행 위치는 유지 (control_mqtt 가 보관, 다시 출발하면 이어서 진행)

        print(
            "\n[STOP]",
            reason,
            flush=True
        )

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

            elif (
                now - self.rearm_since
                >= JUNCTION_REARM_TIME
            ):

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

        self.action = action

        self.drive_wheels(
            FORWARD_SPEED,
            FORWARD_SPEED,
            FORWARD_SPEED,
            FORWARD_SPEED
        )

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

            self.line_dir, self.steer_level = (
                STEER_TABLE[value]
            )

            side = "LEFT" if self.line_dir < 0 else "RIGHT"
            self.action = f"STEER_{self.steer_level}_{side}"

        else:

            # IR=5 (101) 등 판단 불가 -> 이전 조향 유지
            self.action = "KEEP_PREVIOUS"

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

            if (
                now - self.junction_since
                >= JUNCTION_CONFIRM_TIME
            ):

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

        self.move_sides(
            JUNCTION_APPROACH_SPEED,
            JUNCTION_APPROACH_SPEED
        )

    def approach_step(self, now):

        if (
            now - self.approach_started
            < self.approach_duration
        ):
            return

        self.stop_motor()

        self.action = "JUNCTION_STOP"
        self.set_state(ST_J_HOLD)

        # [훅 1] 관제 경로 리스트에서 이 교차로의 행동을 꺼내 실행 (route_exec)
        if route_exec.on_junction(self) is None:
            print("w=STRAIGHT x=REVERSE a=LEFT d=RIGHT", flush=True)
            # 리스트가 비어 할 일 없음 -> 교차로 대기 (상태 보고 STOP)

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

        if (
            now - self.turn_started
            < self.turn_duration
        ):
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

        if (
            now - self.settle_started
            >= TURN_SETTLE_TIME
        ):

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

        self.move_sides(
            self.exit_speed,
            self.exit_speed
        )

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

                elif (
                    now - self.exit_line_since
                    >= EXIT_LINE_CONFIRM_TIME
                ):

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
        if elapsed < (
            self.exit_duration
            + EXIT_EXTRA_SEARCH_TIME
        ):

            self.move_sides(
                EXIT_SEARCH_SPEED,
                EXIT_SEARCH_SPEED
            )

            self.action = "EXIT_SEARCH_LINE"
            return

        # 시간 초과 -> 정지하지 않고 라인트레이싱으로 전환
        print(
            "\n[EXIT TIMEOUT -> CONTINUOUS SEARCH]",
            flush=True
        )

        if self.exit_last_direction is not None:
            self.line_dir = self.exit_last_direction
        else:
            self.line_dir = 0

        self.steer_level = (
            LV_SEARCH if self.line_dir != 0 else LV_NONE
        )

        self.start_follow(keep_direction=True)
        self.follow_step(value, now)

    # ======================================
    # 18. 교차로 탈출 성공
    # ======================================

    def complete_exit(self, value, now):

        print(
            "\n[EXIT LINE FOUND]",
            value
        )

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

                elif (
                    now - self.exit_line_since
                    >= EXIT_LINE_CONFIRM_TIME
                ):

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
    # 18-3. 전방 비상정지 (live_cam.py 연동, 3-3 설정 참고)
    # ======================================

    def notify_drive_mode(self):
        """
        함수이름: notify_drive_mode
        기능: 지금 구동 방향을 전방 감시에 알린다. 후진 상태면 "B"(전방 정지 우회), 그 외는 "F".
        인자: 없음
        리턴값: None: 반환값 없음
        """

        if self.safety is None:
            return

        mode = "B" if self.state in REVERSE_STATES + (ST_R_EXIT,) else "F"

        if mode == self.drive_mode:
            return

        self.drive_mode = mode
        self.safety.set_drive_mode(mode)

    def estop_applies(self):
        """
        함수이름: estop_applies
        기능: 지금 상태가 비상정지를 적용하는 '전진' 동작인지 판단한다.
        인자: 없음
        리턴값: bool: 적용 대상이면 True
        """

        if self.state not in ESTOP_STATES:
            return False

        if self.state in (ST_J_VERIFY, ST_J_APPROACH) and self.junction_reverse:
            return False
            # 후진으로 도착한 교차로의 위치 맞춤 전진은 제외 (교착 방지)

        return True

    def update_estop(self, now):
        """
        함수이름: update_estop
        기능: 매 주기 전방 감시 결과를 반영한다. 전진 동작 중 장애물이면 모터만 정지하고,
              사라지면 멈춘 시간만큼 타이머를 미룬 뒤 하던 동작을 이어간다.
        인자:
            now (float): 현재 시각 (time.monotonic)
        리턴값:
            bool: True 면 비상정지 중이므로 이번 주기 상태별 실행을 건너뜀
        """

        want = (
            self.safety is not None
            and self.safety.should_stop_motor
            and self.estop_applies()
        )

        if self.estop_active:

            if not self.estop_applies():

                self.estop_active = False
                self.estop_since = None

                print(f"\n[ESTOP RELEASED BY STATE CHANGE] state={self.state}", flush=True)
                # 비상정지 중 관제 명령으로 다른 동작이 됨 (B -> 후진, STOP -> 정지 등)
                return False

            if want:
                return True

            self.resume_from_estop(now)
            return False

        if want:

            self.stop_motor()

            self.estop_active = True
            self.estop_since = now

            reason = getattr(self.safety, "stop_reason", "전방 장애물")
            print(
                f"\n[ESTOP] {reason} -> 정지 (state={self.state}, 경로 유지)",
                flush=True
            )
            return True

        return False

    def resume_from_estop(self, now):
        """
        함수이름: resume_from_estop
        기능: 비상정지 해제. 멈춘 시간만큼 시각 값을 뒤로 미루고, 시간 기준 전진 동작은 출력을 다시 건다.
        인자:
            now (float): 현재 시각 (time.monotonic)
        리턴값: None: 반환값 없음
        """

        paused = now - self.estop_since

        for name in ESTOP_TIMER_FIELDS:

            value = getattr(self, name)

            if value is not None:
                setattr(self, name, value + paused)

        self.estop_active = False
        self.estop_since = None

        if self.state == ST_J_APPROACH and self.approach_duration > 0:

            self.move_sides(JUNCTION_APPROACH_SPEED, JUNCTION_APPROACH_SPEED)

        elif self.state == ST_J_EXIT:

            self.move_sides(self.exit_speed, self.exit_speed)

        # DRIVE / STEER 는 다음 follow_step 이 출력을 다시 계산 (변화량 제한으로 부드럽게 출발)
        # J_VERIFY 는 원래 정지 상태라 타이머만 이어감

        print(
            f"\n[ESTOP CLEAR] {paused:.2f}s 정지 후 재개 (state={self.state})",
            flush=True
        )

    def run_junction_command(self, cmd):
        """
        함수이름: run_junction_command
        기능: 교차로 대기(J_HOLD) 상태에서 행동 실행 (route_exec 가 호출, 키보드 w/x/a/d 와 동일)
        인자:
            cmd (str): "S" | "B" | "L" | "R"
        리턴값: None: 반환값 없음
        """

        if cmd == CMD_STRAIGHT:
            self.start_exit(after_turn=False)

        elif cmd == CMD_BACK:
            self.start_reverse_exit()

        elif cmd == CMD_LEFT:
            self.start_turn("LEFT")

        elif cmd == CMD_RIGHT:
            self.start_turn("RIGHT")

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

                if self.ir == 0:
                    print("\n[START WITH IR=0]", flush=True)

                elif self.ir == 7:
                    print("\n[START ON JUNCTION]", flush=True)

            elif key == "x":

                self.junction_armed = True
                self.rearm_since = None

                self.start_reverse()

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

        if (
            now - self.last_print
            < PRINT_INTERVAL
        ):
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
            f"ESTOP={'Y' if self.estop_active else '-'} | "
            f"ACTION={self.action:<20} | "
            f"DIR={self.line_dir:>2} | "
            f"MOTOR={motor_text}",
            flush=True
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



# ==========================================
# 22. 메인 실행
# ==========================================

def parse_args(argv=None):
    """
    함수이름: parse_args
    기능: 명령행 옵션을 읽는다.
    인자:
        argv (list | None): 옵션 목록 (None 이면 sys.argv)
    리턴값: argparse.Namespace: 옵션 값
    """

    parser = argparse.ArgumentParser(description="파이카 주행 + 관제 통신(v0.7) + 전방 비상정지(live_cam.py 연동)")

    parser.add_argument("--no-net", action="store_true", help="관제 통신 없이 키보드만 사용")
    parser.add_argument("--broker", default=MQTT_BROKER_IP, help="MQTT 브로커 주소 (관제 Pi)")
    parser.add_argument("--mqtt-port", type=int, default=MQTT_PORT, help="MQTT 브로커 포트")

    parser.add_argument("--no-safety", action="store_true",
                        help="전방 비상정지 끄기 (live_cam.py 없이 주행 테스트할 때만)")

    return parser.parse_args(argv)


def main(argv=None):
    """
    함수이름: main
    기능: 주행 루프. 센서 -> 키보드 -> route_exec.tick -> 비상정지 -> 상태별 실행 순서로 매 주기 처리한다.
    인자:
        argv (list | None): 명령행 옵션 (None 이면 sys.argv)
    리턴값: None: 반환값 없음
    """

    args = parse_args(argv)

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    use_net = NET_ENABLE and not args.no_net
    use_safety = SAFETY_ENABLE and not args.no_safety

    car = None
    safety = None
    net_started = False
    fd = None
    old_settings = None

    try:

        car = Car()

        if use_safety:
            safety = RemoteSafety(stale_timeout=SAFETY_STALE_TIMEOUT)
            safety.start()
            car.safety = safety
            car.notify_drive_mode()
            # live_cam.py 접속 전·끊김 중에는 전진이 막힘 (후진은 허용)

        if use_net:
            cmd_receiver.start(args.broker, args.mqtt_port)
            status_reporter.start(
                args.broker,
                args.mqtt_port,
                state_getter=lambda: route_exec.report_state(car),
            )
            net_started = True
            # 상태 보고: 0.5초마다 + 바뀌는 즉시 (비상정지 중이면 STOP)

        if sys.stdin.isatty():

            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)

            tty.setcbreak(fd)

        print("====================================")
        print(" FNK0043 STATE MACHINE FOLLOW (MQTT v0.7)")
        print("====================================")
        print("Forward (IR=2):", FORWARD_SPEED)
        print("Approach:", JUNCTION_APPROACH_TIME)
        print("Left turn:", LEFT_90_TIME, "| Right turn:", RIGHT_90_TIME)
        print("Reverse:", REVERSE_SPEED)
        print("====================================")
        print("w=START / STRAIGHT   x=REVERSE")
        print("a=LEFT   d=RIGHT   s=STOP   q=QUIT")
        print("====================================")
        if use_net:
            print(f"관제 통신: MQTT {args.broker}:{args.mqtt_port} "
                  f"({cmd_receiver.CMD_TOPIC} / {status_reporter.STATUS_TOPIC})")
        else:
            print("관제 통신: 꺼짐 (키보드만)")
        print("전방 비상정지:", "켜짐 (live_cam.py 연동)" if use_safety else "꺼짐")
        print("====================================")

        running = True

        while running:

            now = time.monotonic()

            # 센서 읽기
            car.raw = car.infrared.read_all_infrared()
            car.ir = correct_ir(car.raw)

            # 키보드 입력 (수동 테스트용)
            if fd is not None:

                readable, _, _ = select.select([sys.stdin], [], [], 0)

                if readable:

                    key = sys.stdin.read(1)

                    running = car.handle_key(key)

                    if not running:
                        break

            # [훅 2] 관제 계획 수락·거부 + start_cmd 실행 + 회전 중 보류 행동 실행
            route_exec.tick(car)

            # 전방 비상정지 (전진 동작 중 장애물이면 이번 주기 실행을 건너뜀)
            if car.update_estop(now):
                car.print_status(now)
                time.sleep(SENSOR_INTERVAL)
                continue

            # 상태별 실행
            state = car.state

            if state in FOLLOW_STATES:
                car.follow_step(car.ir, now)

            elif state == ST_J_VERIFY:
                car.verify_junction(car.ir, now)

            elif state == ST_J_APPROACH:
                car.approach_step(now)
                # 교차로 중심에 멈추면 [훅 1] route_exec.on_junction(car) 호출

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

            car.print_status(now)

            time.sleep(SENSOR_INTERVAL)

    except KeyboardInterrupt:

        print("\n[INTERRUPTED]")

    except Exception:

        traceback.print_exc()

    finally:

        if car is not None:
            car.close()

        if net_started:
            status_reporter.stop()
            cmd_receiver.stop()

        if safety is not None:
            safety.close()

        if fd is not None and old_settings is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

        print("\n[MOTORS STOPPED]")


if __name__ == "__main__":
    main()
