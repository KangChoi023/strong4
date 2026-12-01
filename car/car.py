import sys
import time
import select
import termios
import tty
import traceback

from motor import Ordinary_Car
from infrared import Infrared


# ==========================================
# 1. 라인트레이싱
# ==========================================

FORWARD_SPEED = 400

TURN_INNER = 200
TURN_OUTER = 650

HARD_INNER = -250
HARD_OUTER = 800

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
# 4. 일반 조향 제어
# ==========================================

MOTOR_SLEW_STEP = 120
FOLLOW_MAX_SPEED = 850


# ==========================================
# 5. IR=0 연속 탐색
# ==========================================

# 짧은 공백에서는 이전 조향 유지
LINE_GAP_HOLD_TIME = 0.12

# IR=0 탐색 시 평균 출력
SEARCH_SPEED = 400

# 좌우 조향 차이
SEARCH_STEER = 150

# 왼쪽 250 / 550
# 오른쪽 550 / 250
# 중앙   400 / 400

# IR=0 자동 정지 없음


# ==========================================
# 6. 보조 함수
# ==========================================

def correct_ir(value):

    if not REVERSE_SENSOR:
        return value

    return (
        ((value & 1) << 2)
        | (value & 2)
        | ((value & 4) >> 2)
    )


def clamp(value, low, high):
    return max(low, min(high, value))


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
# 7. 차량 클래스
# ==========================================

class Car:

    def __init__(self):

        self.motor = Ordinary_Car()
        self.infrared = Infrared()

        self.state = "STOP"
        self.action = "INITIAL_STOP"

        self.raw = 0
        self.ir = 0

        self.last_motor = None

        # 목표 모터 출력
        self.target_left = FORWARD_SPEED
        self.target_right = FORWARD_SPEED

        # -1 왼쪽 / 0 중앙 / 1 오른쪽
        self.last_line_direction = 0

        self.line_lost_since = None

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
    # 8. 모터 출력
    # ======================================

    def move(self, left, right):

        left = int(round(left))
        right = int(round(right))

        command = (left, right)

        if command == self.last_motor:
            return

        self.motor.set_motor_model(
            left,
            left,
            right,
            right
        )

        self.last_motor = command

    def stop_motor(self):

        self.move(0, 0)

    # ======================================
    # 9. 부드러운 출력 변경
    # ======================================

    def smooth_move(self, left, right):

        left = clamp(
            left,
            -FOLLOW_MAX_SPEED,
            FOLLOW_MAX_SPEED
        )

        right = clamp(
            right,
            -FOLLOW_MAX_SPEED,
            FOLLOW_MAX_SPEED
        )

        if self.last_motor is None:

            old_left = 0
            old_right = 0

        else:

            old_left, old_right = self.last_motor

        new_left = step_towards(
            old_left,
            left,
            MOTOR_SLEW_STEP
        )

        new_right = step_towards(
            old_right,
            right,
            MOTOR_SLEW_STEP
        )

        self.move(new_left, new_right)

    # ======================================
    # 10. 전체 정지
    # ======================================

    def stop_all(self, reason="MANUAL_STOP"):

        self.stop_motor()

        self.state = "STOP"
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
    # 11. 라인트레이싱 시작
    # ======================================

    def start_follow(self, keep_direction=False):

        self.state = "FOLLOW"
        self.action = "FOLLOW_START"

        self.line_lost_since = None
        self.junction_since = None

        if not keep_direction:

            self.last_line_direction = 0

            self.target_left = FORWARD_SPEED
            self.target_right = FORWARD_SPEED

        print("\n[FOLLOW START]", flush=True)

    # ======================================
    # 12. 교차로 재인식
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
    # 13. IR=0 연속 탐색
    # ======================================

    def handle_line_gap(self, now):

        if self.line_lost_since is None:

            self.line_lost_since = now

        elapsed = now - self.line_lost_since

        # ----------------------------------
        # 1단계: 짧은 센서 공백
        # ----------------------------------

        if elapsed < LINE_GAP_HOLD_TIME:

            self.smooth_move(
                self.target_left,
                self.target_right
            )

            self.action = "GAP_KEEP_DIRECTION"

            return

        # ----------------------------------
        # 2단계: 방향 유지하며 계속 탐색
        # ----------------------------------

        if self.last_line_direction == -1:

            left = SEARCH_SPEED - SEARCH_STEER
            right = SEARCH_SPEED + SEARCH_STEER

            self.action = "SEARCH_LEFT"

        elif self.last_line_direction == 1:

            left = SEARCH_SPEED + SEARCH_STEER
            right = SEARCH_SPEED - SEARCH_STEER

            self.action = "SEARCH_RIGHT"

        else:

            left = SEARCH_SPEED
            right = SEARCH_SPEED

            self.action = "SEARCH_FORWARD"

        self.smooth_move(left, right)

        # IR=0에서 시간 초과 정지 없음

    # ======================================
    # 14. 라인트레이싱
    # ======================================

    def line_follow(self, value, now):

        self.update_rearm(value, now)

        # ----------------------------------
        # 교차로 감지
        # ----------------------------------

        if value == 7:

            self.line_lost_since = None

            if self.junction_armed:

                self.stop_motor()

                self.state = "VERIFY"
                self.action = "VERIFY_JUNCTION"

                self.junction_since = now

                print("\n[JUNCTION CHECK]")
                return

            self.smooth_move(
                FORWARD_SPEED,
                FORWARD_SPEED
            )

            self.action = "PASS_JUNCTION"
            return

        # ----------------------------------
        # IR=0에서도 계속 이동
        # ----------------------------------

        if value == 0:

            self.handle_line_gap(now)
            return

        # ----------------------------------
        # 라인 재감지
        # ----------------------------------

        if self.line_lost_since is not None:

            print("\n[LINE RECOVERED]")

        self.line_lost_since = None

        # ----------------------------------
        # 센서별 조향
        # ----------------------------------

        if value == 2:

            left = FORWARD_SPEED
            right = FORWARD_SPEED

            self.last_line_direction = 0
            self.action = "FORWARD"

        elif value == 4:

            left = TURN_INNER
            right = TURN_OUTER

            self.last_line_direction = -1
            self.action = "LEFT"

        elif value == 6:

            left = HARD_INNER
            right = HARD_OUTER

            self.last_line_direction = -1
            self.action = "HARD_LEFT"

        elif value == 1:

            left = TURN_OUTER
            right = TURN_INNER

            self.last_line_direction = 1
            self.action = "RIGHT"

        elif value == 3:

            left = HARD_OUTER
            right = HARD_INNER

            self.last_line_direction = 1
            self.action = "HARD_RIGHT"

        elif value == 5:

            self.smooth_move(
                self.target_left,
                self.target_right
            )

            self.action = "KEEP_PREVIOUS"
            return

        else:

            return

        self.target_left = left
        self.target_right = right

        self.smooth_move(left, right)

    # ======================================
    # 15. 교차로 확인
    # ======================================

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

        # 교차로 오인식
        self.junction_since = None

        print("\n[FALSE JUNCTION]")

        self.start_follow()
        self.line_follow(value, now)

    # ======================================
    # 16. 교차로 진입 전진
    # ======================================

    def start_approach(self):

        self.state = "APPROACH"
        self.action = "JUNCTION_APPROACH"

        self.approach_started = time.monotonic()

        self.move(
            JUNCTION_APPROACH_SPEED,
            JUNCTION_APPROACH_SPEED
        )

        print("\n[APPROACH START]")

    def approach_step(self, now):

        if (
            now - self.approach_started
            < JUNCTION_APPROACH_TIME
        ):
            return

        self.stop_motor()

        self.state = "HOLD"
        self.action = "JUNCTION_STOP"

        print("\n[JUNCTION HOLD]")
        print("w=STRAIGHT a=LEFT d=RIGHT")

    # ======================================
    # 17. 교차로 좌우회전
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

        self.state = "TURN"
        self.action = "TURN_" + direction

        self.move(left, right)

        print("\n[TURN START]", direction)

    def turn_step(self, now):

        if (
            now - self.turn_started
            < self.turn_duration
        ):
            return

        self.stop_motor()

        self.state = "SETTLE"
        self.action = "TURN_FINISHED"

        self.settle_started = now

        print("\n[TURN FINISHED]")

    # ======================================
    # 18. 회전 후 안정화
    # ======================================

    def settle_step(self, now):

        self.stop_motor()

        if (
            now - self.settle_started
            >= TURN_SETTLE_TIME
        ):

            self.start_exit(after_turn=True)

    # ======================================
    # 19. 교차로 탈출 시작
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

        self.state = "EXIT"

        # 같은 교차로 재감지 방지
        self.junction_armed = False
        self.rearm_since = None

        self.move(
            self.exit_speed,
            self.exit_speed
        )

        print("\n[EXIT START]")

    # ======================================
    # 20. 교차로 탈출 중 센서 처리
    # ======================================

    def exit_step(self, value, now):

        elapsed = now - self.exit_started

        # ----------------------------------
        # 교차로 내부
        # ----------------------------------

        if value == 7:

            self.exit_line_since = None

        # ----------------------------------
        # 라인 감지
        # ----------------------------------

        elif value in (1, 2, 3, 4, 5, 6):

            observed_direction = (
                direction_from_ir(value)
            )

            if observed_direction is not None:

                self.exit_last_direction = (
                    observed_direction
                )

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

        # ----------------------------------
        # 기본 직진
        # ----------------------------------

        if elapsed < self.exit_duration:
            return

        # ----------------------------------
        # 추가 탐색
        # ----------------------------------

        if elapsed < (
            self.exit_duration
            + EXIT_EXTRA_SEARCH_TIME
        ):

            self.move(
                EXIT_SEARCH_SPEED,
                EXIT_SEARCH_SPEED
            )

            self.action = "EXIT_SEARCH_LINE"

            return

        # ==================================
        # NEW: 정지하지 않고 FOLLOW 전환
        # ==================================

        print(
            "\n[EXIT TIMEOUT -> CONTINUOUS SEARCH]",
            flush=True
        )

        # 탈출 중 마지막 감지 방향 적용
        if self.exit_last_direction is not None:

            self.last_line_direction = (
                self.exit_last_direction
            )

        else:

            # 감지 이력이 없으면 직진 탐색
            self.last_line_direction = 0

        # 방향에 맞는 탐색 출력 설정
        if self.last_line_direction == -1:

            self.target_left = (
                SEARCH_SPEED - SEARCH_STEER
            )

            self.target_right = (
                SEARCH_SPEED + SEARCH_STEER
            )

        elif self.last_line_direction == 1:

            self.target_left = (
                SEARCH_SPEED + SEARCH_STEER
            )

            self.target_right = (
                SEARCH_SPEED - SEARCH_STEER
            )

        else:

            self.target_left = SEARCH_SPEED
            self.target_right = SEARCH_SPEED

        self.start_follow(
            keep_direction=True
        )

        # 현재 센서값으로 즉시 주행
        self.line_follow(value, now)

    # ======================================
    # 21. 교차로 탈출 성공
    # ======================================

    def complete_exit(self, value, now):

        print(
            "\n[EXIT LINE FOUND]",
            value
        )

        print("[EXIT FINISHED]")

        self.junction_armed = False
        self.rearm_since = None

        self.start_follow()

        self.line_follow(value, now)

    # ======================================
    # 22. 키보드 제어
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

        # ==================================
        # NEW: IR=0이어도 w 시작 허용
        # ==================================

        if self.state == "STOP":

            if key == "w":

                self.junction_armed = True
                self.rearm_since = None

                self.start_follow()

                if self.ir == 0:

                    print(
                        "\n[START WITH IR=0]",
                        flush=True
                    )

                    print(
                        "[SEARCH FORWARD 400]",
                        flush=True
                    )

                elif self.ir == 7:

                    print(
                        "\n[START ON JUNCTION]",
                        flush=True
                    )

            return True

        # ----------------------------------
        # 교차로 HOLD 상태
        # ----------------------------------

        if self.state == "HOLD":

            if key == "w":

                self.start_exit(
                    after_turn=False
                )

            elif key == "a":

                self.start_turn("LEFT")

            elif key == "d":

                self.start_turn("RIGHT")

            return True

        return True

    # ======================================
    # 23. 상태 로그
    # ======================================

    def print_status(self, now):

        if (
            now - self.last_print
            < PRINT_INTERVAL
        ):
            return

        print(
            f"RAW={self.raw} | "
            f"IR={self.ir} | "
            f"STATE={self.state:<10} | "
            f"ACTION={self.action:<24} | "
            f"DIR={self.last_line_direction} | "
            f"MOTOR={self.last_motor}",
            flush=True
        )

        self.last_print = now

    # ======================================
    # 24. 종료
    # ======================================

    def close(self):

        self.stop_motor()

        if hasattr(self.motor, "close"):
            self.motor.close()

        if hasattr(self.infrared, "close"):
            self.infrared.close()


# ==========================================
# 25. 메인 실행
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
        print(" FNK0043 FINAL CONTINUOUS FOLLOW")
        print("====================================")
        print("Forward:", FORWARD_SPEED)
        print("Turn:", TURN_INNER, TURN_OUTER)
        print("Hard:", HARD_INNER, HARD_OUTER)
        print("Search:", SEARCH_SPEED, SEARCH_STEER)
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
            car.raw = (
                car.infrared.read_all_infrared()
            )

            car.ir = correct_ir(car.raw)

            # 키보드 입력
            if fd is not None:

                readable, _, _ = select.select(
                    [sys.stdin],
                    [],
                    [],
                    0
                )

                if readable:

                    key = sys.stdin.read(1)

                    running = car.handle_key(key)

                    if not running:
                        break

            # 상태별 실행
            if car.state == "FOLLOW":

                car.line_follow(car.ir, now)

            elif car.state == "VERIFY":

                car.verify_junction(car.ir, now)

            elif car.state == "APPROACH":

                car.approach_step(now)

            elif car.state == "TURN":

                car.turn_step(now)

            elif car.state == "SETTLE":

                car.settle_step(now)

            elif car.state == "EXIT":

                car.exit_step(car.ir, now)

            # STOP/HOLD는 정지 유지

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
