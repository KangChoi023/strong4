import sys
import time
import select
import termios
import tty
import traceback

from motor import Ordinary_Car
from infrared import Infrared


# ==========================================
# 0. 상태 머신 정의
# ==========================================
#
#  car_control_mqtt_ver1.py 에서 통신(MQTT)을 빼고,
#  교차로 동작을 '시간'이 아니라 '센서 확인'으로 끝나게 바꾼 버전.
#  교차로에서의 판단은 키보드(w/a/d/x)로 한다.
#
#  [라인트레이싱 상태] - ver1 과 동일
#
#    IR == 2       -> DRIVE : 정상 직진
#    IR == 7       -> 교차로 시퀀스 진입 (정지)
#    그 외 전부    -> STEER : 좌우 차등 조향
#
#  [교차로 시퀀스]
#
#    J_VERIFY -> J_APPROACH -> J_HOLD --(w)--> J_ALIGN -> 라인트레이싱
#                                     --(a/d)-> J_ALIGN -> J_TURN -> J_SETTLE -> 라인트레이싱
#                                     --(x)--> R_EXIT -> R_DRIVE / R_STEER
#
#    J_ALIGN : 직진 팔에 차 방향을 맞춤 (기울어 들어온 각도 제거)
#              7   -> 아직 노드 위 -> 앞으로 조금 전진
#              4/6 -> 라인이 왼쪽  -> 천천히 왼쪽으로 회전
#              1/3 -> 라인이 오른쪽 -> 천천히 오른쪽으로 회전
#              2   -> 정렬 완료
#    J_TURN  : LEAVE - 가운데 센서가 꺼질 때까지 회전 (직진 팔을 벗어남)
#              SEEK  - 가운데 센서가 다시 켜지는 순간 정지 (목표 팔 도착)
#              -> 시간이 아니라 센서로 끝나므로 배터리·바닥 상태 영향이 적음
#
#  [후진 라인트레이싱] - ver1 과 동일 (x 키)
#
#  [교차로 대기(J_HOLD) 키]
#    w = 직진 / x = 후진 직진 / a = 좌회전 / d = 우회전
#
#  STOP : 정지 (시작 대기 / s 키 / 회전 시간 초과)
#
#  센서 비트 (REVERSE_SENSOR 보정 후)
#    4 = 왼쪽(100), 2 = 가운데(010), 1 = 오른쪽(001)

ST_STOP = "STOP"
ST_DRIVE = "DRIVE"
ST_STEER = "STEER"
ST_J_VERIFY = "J_VERIFY"
ST_J_APPROACH = "J_APPROACH"
ST_J_HOLD = "J_HOLD"
ST_J_ALIGN = "J_ALIGN"
ST_J_TURN = "J_TURN"
ST_J_SETTLE = "J_SETTLE"
ST_R_DRIVE = "R_DRIVE"
ST_R_STEER = "R_STEER"
ST_R_EXIT = "R_EXIT"

FOLLOW_STATES = (ST_DRIVE, ST_STEER)
REVERSE_STATES = (ST_R_DRIVE, ST_R_STEER)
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
JUNCTION_APPROACH_TIME = 0.05

JUNCTION_TURN_SPEED = 1350
# 회전 LEAVE 단계(직진 팔 벗어나기) 출력. ver1 과 같은 값
JUNCTION_TURN_FORWARD_BIAS = 150
# 회전할 때 양쪽 바퀴에 더하는 전진 보정 (ver1 과 동일)

TURN_SEEK_SPEED = 1050
# 회전 SEEK 단계(목표 팔 찾기) 출력 (실제 바퀴: 역회전 -1200 / 정회전 +1500)
# 낮을수록 라인을 덜 지나치지만, 너무 낮으면 바퀴가 안 돎 (12/4 테스트로 1350 확인)

SPIN_START_BOOST_SPEED = 1800
# 멈춘 상태에서 제자리 회전을 시작할 때 처음 잠깐만 쓰는 출력 (회전 LEAVE / 정렬 회전)
# 멈춘 바퀴를 출발시키는 힘(정지 마찰)이 돌고 있는 바퀴를 유지하는 힘보다 커서 필요
# 역회전 바퀴가 그래도 안 돌면 올리기 (car_movement_test 의 M 0.15 -2000 2000 으로 확인)
SPIN_START_BOOST_TIME = 0.15
# 출발 보정 시간 (car2.py 의 출발 보정과 같은 0.15초)

TURN_LEAVE_CONFIRM_TIME = 0.04
# 가운데 센서가 이 시간 동안 계속 꺼져 있어야 '직진 팔을 벗어났다'고 판단 (센서 잡음 방지)

TURN_MAX_TIME = 3.0
# 회전 시작부터 이 시간 안에 목표 팔을 못 찾으면 정지
# 정상 회전에 걸리는 시간을 재서 그 2~3배로 잡을 것

TURN_SETTLE_TIME = 0.10
# 회전 후 잠깐 정지 (관성 가라앉히기)


# ==========================================
# 3. 교차로 정렬 (J_ALIGN)
# ==========================================

ALIGN_SPIN_SPEED = 1200
# 정렬할 때 제자리 회전 출력 (출발 보정 0.15초가 끝난 뒤)
# 역회전 바퀴를 SEEK 에서 돌았던 값(-1200)과 같게 맞춤
# 정렬이 라인을 자주 지나치면(HUNTING) 낮추고, 안 돌면(STALL) 높이기

ALIGN_PULSE_ON = 0.0
# 0 이면 계속 회전 (기본)
# 낮은 출력에서 바퀴가 안 돌면 0.03 처럼 넣고 ALIGN_SPIN_SPEED 를 높여서 '세게 짧게 끊어서' 회전
ALIGN_PULSE_OFF = 0.04
# 펄스 모드에서 한 번 돌고 쉬는 시간

ALIGN_CREEP_SPEED = 400
# 센서가 아직 7(노드 위)이면 이 출력으로 앞으로 조금씩 전진
ALIGN_CREEP_MAX_TIME = 0.6
# 이 시간 넘게 전진해도 계속 7이면 정렬 없이 다음 동작으로

ALIGN_MAX_REVERSALS = 4
# 좌우 방향을 이만큼 바꿔도 2를 못 맞추면(헌팅) 지금 상태로 정렬 완료 처리
ALIGN_STALL_TIME = 0.8
# 정렬 중 센서값이 이 시간 동안 안 바뀌면(출력이 약해 차가 안 돎) 지금 상태로 정렬 완료 처리


# ==========================================
# 3-0. 후진 통과 라인 확인
# ==========================================

EXIT_LINE_CONFIRM_TIME = 0.04
# x 로 교차로를 후진 통과할 때 뒤쪽 라인이 이 시간 동안 보이면 라인을 찾은 것으로 판단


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

        # 교차로 정렬
        self.junction_cmd = None
        # 정렬 후 실행할 동작 (STRAIGHT / LEFT / RIGHT)
        self.align_started = 0.0
        self.align_dir = 0
        self.align_reversals = 0
        self.align_value = None
        self.align_value_since = 0.0
        self.align_spin_since = 0.0
        # 정렬 회전을 시작한(또는 방향을 바꾼) 시각. 출발 보정에 사용

        # 회전
        self.turn_started = 0.0
        self.turn_dir = 0
        self.turn_phase = None
        self.turn_off_since = None
        self.settle_started = 0.0

        # 후진 통과
        self.exit_started = 0.0
        self.exit_line_since = None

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

        self.set_state(ST_STOP)
        self.action = reason

        self.line_lost_since = None
        self.junction_since = None
        self.rearm_since = None

        self.exit_line_since = None

        self.junction_reverse = False
        self.r_exit_crossed = False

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

        print("\n[JUNCTION] w=직진 x=후진 a=좌회전 d=우회전", flush=True)
        # 교차로 중심에 멈춤. 다음 동작은 키보드로 결정

    # ======================================
    # 14. 교차로 정렬 (J_ALIGN)
    # ======================================
    #
    #  교차로 중심에 멈추면 센서(차 앞쪽)는 직진 팔 위에 있다.
    #  이때 센서값으로 차가 기울어진 방향을 알 수 있으므로,
    #  가운데 센서(2)에 라인이 오도록 제자리에서 살짝 돌려 방향을 맞춘다.

    def spin(self, direction, speed, bias=0):
        """제자리 회전. direction -1 = 왼쪽(반시계), 1 = 오른쪽(시계)"""

        self.move_sides(
            direction * speed + bias,
            -direction * speed + bias
        )
        # 왼쪽 회전이면 왼쪽 바퀴 뒤로(-), 오른쪽 바퀴 앞으로(+)

    def start_align(self, cmd):
        """J_HOLD 에서 w/a/d 를 누르면 호출. cmd = STRAIGHT / LEFT / RIGHT"""

        now = time.monotonic()

        self.junction_cmd = cmd
        # 정렬이 끝나면 실행할 동작

        self.align_started = now
        self.align_dir = 0
        self.align_reversals = 0
        self.align_value = None
        self.align_value_since = now

        self.junction_armed = False
        self.rearm_since = None
        # 정렬·회전 뒤 같은 교차로를 다시 인식하지 않도록 잠금

        self.action = "ALIGN_" + cmd
        self.set_state(ST_J_ALIGN)

    def align_step(self, value, now):

        elapsed = now - self.align_started

        # 1) 아직 노드 위(7) -> 조금 더 전진 (approach 가 짧았던 경우)
        if value == 7:

            if elapsed < ALIGN_CREEP_MAX_TIME:
                self.action = "ALIGN_CREEP"
                self.move_sides(ALIGN_CREEP_SPEED, ALIGN_CREEP_SPEED)
                return

            self.finish_align("CREEP_TIMEOUT")
            return

        # 2) 가운데 센서만 라인 -> 정렬 완료
        if value == 2:
            self.finish_align("OK")
            return

        # 3) 센서값이 오래 안 바뀜 -> 출력이 약해 안 도는 것으로 보고 정렬 완료 처리
        if value != self.align_value:
            self.align_value = value
            self.align_value_since = now

        elif now - self.align_value_since >= ALIGN_STALL_TIME:
            self.finish_align("STALL")
            return

        # 4) 돌 방향 결정 (라인이 보이는 쪽으로)
        direction = direction_from_ir(value)
        # 4/6 -> -1(왼쪽), 1/3 -> 1(오른쪽), 0/5 -> None(판단 불가)

        if direction is None:
            direction = self.align_dir
            # 판단 불가면 하던 방향 유지

        if direction == 0:
            self.finish_align("NO_LINE")
            return
            # 처음부터 라인이 안 보이면 돌 방향을 알 수 없음

        if direction != self.align_dir:

            self.align_spin_since = now
            # 처음 돌기 시작하거나 방향이 바뀜 = 바퀴가 멈췄다 다시 출발 -> 출발 보정 시작

            if self.align_dir != 0:

                self.align_reversals += 1
                # 방향이 바뀜 = 라인을 지나쳐서 되돌아가는 중

                if self.align_reversals > ALIGN_MAX_REVERSALS:
                    self.finish_align("HUNTING")
                    return

        self.align_dir = direction

        # 5) 회전 (펄스 모드면 켜고 끄기 반복)
        period = ALIGN_PULSE_ON + ALIGN_PULSE_OFF
        pulse_on = ALIGN_PULSE_ON <= 0 or (elapsed % period) < ALIGN_PULSE_ON

        side = "LEFT" if direction < 0 else "RIGHT"
        self.action = f"ALIGN_SPIN_{side}"

        boosting = now - self.align_spin_since < SPIN_START_BOOST_TIME
        # 돌기 시작한 직후인지

        if pulse_on:
            self.spin(direction, SPIN_START_BOOST_SPEED if boosting else ALIGN_SPIN_SPEED)
        else:
            self.stop_motor()

    def finish_align(self, reason):

        self.stop_motor()

        elapsed = time.monotonic() - self.align_started
        print(
            f"\n[ALIGN {reason}] IR={self.ir} {elapsed:.2f}s"
            f" (방향 전환 {self.align_reversals}회)",
            flush=True
        )
        # OK 가 아닌 결과가 자주 나오면 정렬 출력값을 조정할 것

        if self.junction_cmd == "STRAIGHT":
            self.start_follow()
            # 센서가 이미 직진 팔 위에 있으므로 바로 라인트레이싱
            # (junction_armed 가 잠겨 있어 7이 보여도 교차로로 다시 인식하지 않음)
        else:
            self.start_turn(self.junction_cmd)

    # ======================================
    # 15. 교차로 좌우회전 (J_TURN) - 센서로 끝나는 회전
    # ======================================
    #
    #  정렬이 끝나면 가운데 센서는 직진 팔 위에 있다.
    #  LEAVE : 가운데 센서가 꺼질 때까지 돈다 (직진 팔을 벗어남)
    #  SEEK  : 출력을 낮추고, 가운데 센서가 다시 켜지는 순간 멈춘다
    #          정렬된 상태에서 처음 만나는 팔 = 90도 옆 팔 = 목표

    def start_turn(self, direction):

        self.turn_started = time.monotonic()
        self.turn_dir = -1 if direction == "LEFT" else 1
        self.turn_phase = "LEAVE"
        self.turn_off_since = None

        self.action = "TURN_LEAVE_" + direction
        self.set_state(ST_J_TURN)

        self.spin(self.turn_dir, SPIN_START_BOOST_SPEED, JUNCTION_TURN_FORWARD_BIAS)
        # 멈춘 상태에서 출발하므로 처음 0.15초는 출발 보정 출력으로

    def turn_step(self, value, now):

        elapsed = now - self.turn_started

        if elapsed >= TURN_MAX_TIME:
            self.stop_all("TURN_TIMEOUT")
            return
            # 목표 팔을 못 찾음 -> 엉뚱한 곳으로 가지 않도록 정지 (w 로 다시 출발 가능)

        center_on = bool(value & 2)
        # 가운데 센서에 라인이 보이는지

        if self.turn_phase == "LEAVE":

            if elapsed >= SPIN_START_BOOST_TIME:
                self.spin(self.turn_dir, JUNCTION_TURN_SPEED, JUNCTION_TURN_FORWARD_BIAS)
                # 출발 보정이 끝나면 원래 LEAVE 출력으로 (같은 값이면 모터에 다시 보내지 않음)

            if center_on:
                self.turn_off_since = None
                return
                # 아직 직진 팔 위

            if self.turn_off_since is None:
                self.turn_off_since = now
                return

            if now - self.turn_off_since < TURN_LEAVE_CONFIRM_TIME:
                return
                # 잠깐 꺼진 것(잡음)인지 확인하는 중

            self.turn_phase = "SEEK"
            self.action = "TURN_SEEK"
            print(f"\n[TURN LEAVE OK] {elapsed:.2f}s", flush=True)

            self.spin(self.turn_dir, TURN_SEEK_SPEED, JUNCTION_TURN_FORWARD_BIAS)
            return

        # SEEK 단계
        if not center_on or value == 7:
            return
            # 7 은 노드 위라서 팔이 아님

        self.stop_motor()

        print(f"\n[TURN FOUND ARM] IR={value} {elapsed:.2f}s", flush=True)

        self.action = "TURN_FINISHED"
        self.set_state(ST_J_SETTLE)
        self.settle_started = now

    # ======================================
    # 16. 회전 후 안정화 -> 라인트레이싱
    # ======================================

    def settle_step(self, now):

        self.stop_motor()

        if now - self.settle_started < TURN_SETTLE_TIME:
            return

        self.line_dir = -self.turn_dir
        self.steer_level = LV_SOFT
        # 관성으로 라인을 지나쳤다면 라인은 회전 반대쪽에 있음
        # 라인을 놓쳤을 때 그쪽으로 찾도록 미리 넣어둠

        self.start_follow(keep_direction=True)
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
                self.start_align("STRAIGHT")

            elif key == "x":
                self.start_reverse_exit()
                # 후진 통과는 ver1 과 동일 (정렬하지 않음)

            elif key == "a":
                self.start_align("LEFT")

            elif key == "d":
                self.start_align("RIGHT")
            # w/a/d 는 먼저 정렬(J_ALIGN)한 뒤 직진 또는 회전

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

def main():

    car = None
    fd = None
    old_settings = None

    try:

        car = Car()

        if sys.stdin.isatty():

            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)

            tty.setcbreak(fd)

        print("====================================")
        print(" ALIGN + SENSOR TURN (keyboard)")
        print("====================================")
        print("Forward (IR=2):", FORWARD_SPEED)
        print("Approach:", JUNCTION_APPROACH_TIME)
        print("Align spin:", ALIGN_SPIN_SPEED,
              "| pulse:", ALIGN_PULSE_ON, "/", ALIGN_PULSE_OFF,
              "| creep:", ALIGN_CREEP_SPEED)
        print("Turn leave:", JUNCTION_TURN_SPEED,
              "| seek:", TURN_SEEK_SPEED,
              "| max:", TURN_MAX_TIME)
        print("Reverse:", REVERSE_SPEED)
        print("====================================")
        print("w=START / STRAIGHT")
        print("x=REVERSE")
        print("a=LEFT")
        print("d=RIGHT")
        print("s=STOP")
        print("q=QUIT")
        print("====================================")

        running = True

        while running:

            now = time.monotonic()

            # 센서 읽기
            car.raw = car.infrared.read_all_infrared()
            car.ir = correct_ir(car.raw)

            # 키보드 입력
            if fd is not None:

                readable, _, _ = select.select(
                    [sys.stdin], [], [], 0
                )

                if readable:

                    key = sys.stdin.read(1)

                    running = car.handle_key(key)

                    if not running:
                        break

            # 상태별 실행
            state = car.state

            if state in FOLLOW_STATES:
                car.follow_step(car.ir, now)

            elif state == ST_J_VERIFY:
                car.verify_junction(car.ir, now)

            elif state == ST_J_APPROACH:
                car.approach_step(now)

            elif state == ST_J_ALIGN:
                car.align_step(car.ir, now)

            elif state == ST_J_TURN:
                car.turn_step(car.ir, now)

            elif state == ST_J_SETTLE:
                car.settle_step(now)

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

        if (
            fd is not None
            and old_settings is not None
        ):

            termios.tcsetattr(
                fd,
                termios.TCSADRAIN,
                old_settings
            )

        print("\n[MOTORS STOPPED]")


if __name__ == "__main__":
    main()
