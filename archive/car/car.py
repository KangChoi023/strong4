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
#    J_EXIT 에서 라인을 다시 잡으면 DRIVE / STEER 로 복귀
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

FOLLOW_STATES = (ST_DRIVE, ST_STEER)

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
FORWARD_SPEED = 400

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
    LV_SOFT:   (250,  600,   300,  550),
    LV_HARD:   (100,  750,   250,  750),
    LV_SEARCH: (100,  650,   250,  650),
}

# 조향 중 뒷바퀴 최소 출력 (조향 중 뒷바퀴는 절대 정지/역회전하지 않음)
REAR_MIN_SPEED = 250

# 앞-안쪽 바퀴 최소 출력
#   0  = 역회전 금지 (권장, 헛돌기 방지)
#   음수 = 역회전 허용 (바닥 마찰이 좋아 더 급하게 꺾어야 할 때만)
FRONT_INNER_MIN = 0

# 라인 놓침(IR=0) + 마지막 방향이 중앙일 때 직진 탐색 속도
SEARCH_FORWARD_SPEED = 350

# IR 값 -> (방향, 조향 단계)   방향: -1 왼쪽 / 1 오른쪽
STEER_TABLE = {
    4: (-1, LV_SOFT),
    6: (-1, LV_HARD),
    1: (1, LV_SOFT),
    3: (1, LV_HARD),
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
# IR=0(라인 놓침) 중에도 킥을 쓸지
#   False 권장: 라인 놓침 중엔 값이 계속 0이라 킥이 주기적으로 끼어들어
#   직전 조향 유지가 끊김
KICK_ON_LINE_LOST = False
#            앞in  앞out  뒤in  뒤out
KICK_PROFILE = (450, 850,   450,  850)

# 출력 상한 (세트장 크기 고려)
FOLLOW_MAX_SPEED = 1000

# 출력 변화량 제한 (주기당)
#   너무 크면 출력이 급변하면서 바퀴가 헛돌기 쉬움
FRONT_SLEW_STEP = 250
REAR_SLEW_STEP = 150

# ------------------------------------------
# 라인 놓침(IR=0) 처리
# ------------------------------------------
# True : 직전 조향 신호(방향 + 세기)를 라인을 다시 찾을 때까지 그대로 유지
# False: LINE_GAP_HOLD_TIME 동안만 유지 후 SEARCH 프로파일로 탐색 (이전 방식)
LOST_KEEP_STEER = True

# 0보다 크면: IR=0이 이 시간 이상 지속될 때 약한 조향(SOFT)을 강한 조향(HARD)으로 강화
# 0 = 사용 안 함 (직전 신호 그대로 유지)
LOST_ESCALATE_TIME = 0.0

# IR=2가 이 시간 이상 연속돼야 조향 기억을 지움
#   크게 틀어지는 도중 2가 순간적으로 스쳐도 직전 조향 신호가 유지됨
STEER_MEMORY_CLEAR_TIME = 0.15

# 기억된 조향이 없을 때(직진 중 끊김) 짧은 공백 판단 시간
LINE_GAP_HOLD_TIME = 0.12

SENSOR_INTERVAL = 0.02
PRINT_INTERVAL = 0.10

REVERSE_SENSOR = True


# ==========================================
# 2. 교차로 설정
# ==========================================

JUNCTION_CONFIRM_TIME = 0.08
JUNCTION_REARM_TIME = 0.25

JUNCTION_APPROACH_SPEED = 400
JUNCTION_APPROACH_TIME = 0.50

JUNCTION_TURN_SPEED = 1500

LEFT_90_TIME = 0.90
RIGHT_90_TIME = 0.90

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

        # IR=2 연속 시작 시각 (조향 기억 삭제 판단용)
        self.drive_since = None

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

        # 라인 놓침 중에는 킥 생략 (직전 조향 유지 우선)
        if value == 0 and not KICK_ON_LINE_LOST:
            self.kick_until = None
            self.stall_value = None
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
        self.exit_last_direction = None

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
        self.drive_since = None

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
            self.drive_step("PASS_JUNCTION", now)
            return

        # ---------- IR == 2 : 정상 직진 ----------
        if event == EV_DRIVE:

            self.set_state(ST_DRIVE)
            self.drive_step("FORWARD", now)
            return

        # ---------- 그 외 : 조향 ----------
        self.set_state(ST_STEER)
        self.steer_step(value, now)

    # --------------------------------------
    # DRIVE
    # --------------------------------------

    def drive_step(self, action, now):

        if self.line_lost_since is not None:
            print("\n[LINE RECOVERED]")

        self.line_lost_since = None

        # 조향 기억은 IR=2가 일정 시간 지속될 때만 삭제
        #   (크게 틀어지는 도중 2가 한두 번 스치는 노이즈로
        #    직전 조향 신호가 지워지는 것을 방지)
        if self.drive_since is None:
            self.drive_since = now

        if now - self.drive_since >= STEER_MEMORY_CLEAR_TIME:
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

        self.drive_since = None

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

            print(
                f"\n[LINE LOST] keep dir={self.line_dir}"
                f" level={self.steer_level}",
                flush=True
            )

        elapsed = now - self.line_lost_since

        # 기억된 조향이 없음 (직진 중 라인이 끊김) -> 직진 탐색
        if self.line_dir == 0 or self.steer_level == LV_NONE:

            self.action = "LOST_FORWARD"

            if elapsed < LINE_GAP_HOLD_TIME:
                self.apply_steer(0, LV_NONE)
            else:
                self.apply_steer(0, LV_SEARCH)

            return

        side = "LEFT" if self.line_dir < 0 else "RIGHT"

        # ----------------------------------
        # 직전 조향 신호 유지 (라인 재감지까지 계속)
        # ----------------------------------
        if LOST_KEEP_STEER:

            level = self.steer_level

            # 옵션: 오래 못 찾으면 약한 조향 -> 강한 조향
            if (
                LOST_ESCALATE_TIME > 0
                and elapsed >= LOST_ESCALATE_TIME
                and level == LV_SOFT
            ):
                level = LV_HARD

            self.action = f"LOST_HOLD_{level}_{side}"
            self.apply_steer(self.line_dir, level)
            return

        # ----------------------------------
        # (이전 방식) 짧게 유지 후 SEARCH 프로파일
        # ----------------------------------
        if elapsed < LINE_GAP_HOLD_TIME:

            self.action = "GAP_HOLD"
            self.apply_steer(self.line_dir, self.steer_level)
            return

        self.action = f"SEARCH_{side}"
        self.apply_steer(self.line_dir, LV_SEARCH)

    # ======================================
    # 12. 교차로 진입 / 확인
    # ======================================

    def enter_junction(self, now):

        self.stop_motor()

        self.line_lost_since = None
        self.junction_since = now

        self.action = "VERIFY_JUNCTION"
        self.set_state(ST_J_VERIFY)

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

        self.start_follow()
        self.follow_step(value, now)

    # ======================================
    # 13. 교차로 진입 전진
    # ======================================

    def start_approach(self):

        self.action = "JUNCTION_APPROACH"
        self.set_state(ST_J_APPROACH)

        self.approach_started = time.monotonic()

        self.move_sides(
            JUNCTION_APPROACH_SPEED,
            JUNCTION_APPROACH_SPEED
        )

    def approach_step(self, now):

        if (
            now - self.approach_started
            < JUNCTION_APPROACH_TIME
        ):
            return

        self.stop_motor()

        self.action = "JUNCTION_STOP"
        self.set_state(ST_J_HOLD)

        print("w=STRAIGHT a=LEFT d=RIGHT")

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

            return True

        # 교차로 대기 상태
        if self.state == ST_J_HOLD:

            if key == "w":
                self.start_exit(after_turn=False)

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
        print(" FNK0043 STATE MACHINE FOLLOW")
        print("====================================")
        print("Forward (IR=2):", FORWARD_SPEED)
        print("Steer profile (Fin,Fout,Rin,Rout):")
        for lv, prof in STEER_PROFILE.items():
            print(f"  {lv:<7}", prof)
        print("Rear min (steer):", REAR_MIN_SPEED)
        print("Front inner min:", FRONT_INNER_MIN)
        print("Kick:", KICK_ENABLE, KICK_PROFILE,
              "after", STALL_DETECT_TIME, "s")
        print("Approach:", JUNCTION_APPROACH_TIME)
        print("Left turn:", LEFT_90_TIME)
        print("Right turn:", RIGHT_90_TIME)
        print("Turn exit:", TURN_EXIT_TIME)
        print("====================================")
        print("w=START / STRAIGHT")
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

            elif state == ST_J_TURN:
                car.turn_step(now)

            elif state == ST_J_SETTLE:
                car.settle_step(now)

            elif state == ST_J_EXIT:
                car.exit_step(car.ir, now)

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
