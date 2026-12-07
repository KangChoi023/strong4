# ==========================================
# turn_test.py  - 교차로 90도 회전 튜닝용 테스트 (v4)
# ==========================================
#  v4 (2026-12-03) 추가
#    - x : 후진. 뒤쪽 노드까지 라인 따라 후진 -> 교차로를 보면 정지 -> 살짝 전진해서 노드 위에 맞춤
#          (car3.py 의 x 와 같은 동작. 차를 손으로 옮기지 않고 같은 노드에서 회전을 반복할 수 있음)
#    - 명령 처리 중 오류가 나도 프로그램이 꺼지지 않음: 모터 정지 + 오류 내용을 화면 / 결과 파일에 남기고 다음 명령
#    - 회전 후 맞추기(ALIGN) 가 없는 예전 car3.py 여도 꺼지지 않음 (시작할 때 경고. PC 의 car3.py 로 바꾸는 것을 권장)
#      (파이의 car3.py 에 ST_J_ALIGN 이 없어서 x / a / d 에서 AttributeError 로 꺼졌던 것)
#    - a / d 처음 값 : 0.65초 / 속도 1500 / 전진 보정 50 (= a 0.65 1500 50, d 0.65 1500 50)
#    - m : 수동 회전. a / d 를 누르고 있는 동안 회전, 떼면 정지 (누른 시간 합계를 기록)
# ==========================================
#  car3.py 의 라인트레이싱 / 교차로 정지 / 회전 / 탈출 동작과 배터리 보정을 그대로 불러와서
#  "노드까지 전진 -> 노드에서 회전 -> 다음 노드까지 전진" 을 한 단계씩 해 보는 프로그램.
#  실제 주행과 똑같은 위치에서 회전하므로 손으로 놓는 위치 오차가 없음.
#  회전도 car3.py 와 똑같이: 정해진 시간 회전 (새 라인이 가운데 오면 일찍 멈춤)
#                          -> 라인이 가운데가 아니면 천천히 맞추기 -> 노드에서 대기
#
#  실행 : car3.py, motor.py, infrared.py, pca9685.py 와 같은 폴더에서
#         python3 turn_test.py          (sudo 없이)
#
#  사용법
#    1. 차를 노드 몇 cm 앞 라인 위에 놓는다
#    2. w  -> 라인트레이싱으로 다음 노드까지 가서 car3.py 와 똑같이 멈춤
#    3. a / d -> 그 자리에서 회전 (회전 시간 / 속도 / 전진 보정 바꿔 가며)
#    4. w  -> 노드를 빠져나가 다음 노드까지. 빠져나갈 때 라인이 흐르는 방향으로 실제 각도 판단
#       (차를 다시 노드 앞에 놓고 1 부터 반복해도 됨)
#
#  명령
#    w                  전진: 다음 노드까지 라인트레이싱 후 정지
#    x                  후진: 뒤쪽 노드까지 라인 따라 후진 -> 교차로 보면 정지 -> 살짝 전진해서 노드 위에 맞춤
#    x 0.25             위치 맞춤 전진 시간 0.25초로 바꿔서 (0 = 센서가 교차로를 본 자리에서 정지)
#    x 0.25 450         위치 맞춤 전진 0.25초, 출력 450
#    a / d              좌 / 우회전 (지금 설정. 처음 값 0.65초 / 속도 1500 / 전진 보정 50)
#    a 0.68             좌회전 시간 0.68초로 바꿔서 (이후 a 는 0.68)
#    d 0.72 1450        우회전 0.72초, 회전 속도 1450
#    a 0.85 1500 0      좌회전 0.85초, 속도 1500, 전진 보정 0 (제자리 회전)
#    m                  수동 회전: a / d 를 누르고 있는 동안 회전, 떼면 정지, 엔터 = 끝
#    m 1000             수동 회전을 속도 1000 으로 (안 적으면 a / d 회전 속도)
#    (엔터만)           방금 명령 그대로 다시
#    v                  배터리 다시 재기
#    r                  결과 표
#    q                  종료 (결과 표 + car3.py 에 넣을 값)
#    움직이는 중에 엔터  즉시 정지
#
#  속도 / 전진 보정은 car3.py 에 적는 값(기준 전압 기준)으로 입력.
#  실제 출력은 car3.py 와 똑같이 배터리 배율을 곱해서 나감.
# ==========================================

import os
import select
import sys
import termios
import time
import traceback
import tty
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import car3  # noqa: E402  (car3.py 의 설정 / 동작 / 배터리 측정을 그대로 사용)

ST_J_SETTLE = getattr(car3, "ST_J_SETTLE", None)
ST_J_ALIGN = getattr(car3, "ST_J_ALIGN", None)
HAS_ALIGN = ST_J_ALIGN is not None
# 예전 car3.py 에는 회전 후 맞추기(ALIGN) / 안정화(SETTLE) 상태가 없음 -> 없으면 None (어떤 상태와도 안 같음)

# ==========================================
# 설정
# ==========================================

START_LEFT_TIME = 0.65
START_RIGHT_TIME = 0.65
START_TURN_SPEED = 1500
START_TURN_BIAS = 50
# 시작할 때 a / d 값 (= a 0.65 1500 50, d 0.65 1500 50). 실험에서 가장 나았던 값
# 회전 속도 / 전진 보정은 a / d 가 같이 씀 (car3.py 에도 1개씩이라)
# None 으로 두면 car3.py 에 적힌 값 사용

BACK_APPROACH_TIME = 0.10
# x 로 후진하다 교차로를 보고 멈춘 뒤 '살짝 전진'하는 시간 (초). 0 = 센서가 교차로를 본 자리에서 그대로
#   후진은 관성으로 조금 더 밀려나서 살짝 앞으로 되돌림
#   car3.py 의 REVERSE_JUNCTION_APPROACH_TIME 은 0.35 인데, 로그상 노드 검은 영역이 길어서
#   (w 로 도착하면 위치 맞춤 0.25초 내내 센서가 검은 영역 위) 0.35 는 너무 많이 나갈 것 같아 작게 시작
#   맞는지 확인: x 로 도착한 뒤 w 로 출발 -> '주행 센서' 맨 앞 7(..초) 가
#               w 로 도착한 뒤 w 로 출발할 때와 비슷하면 같은 위치
#               7 이 더 길면 차가 더 뒤에 있음 -> 늘림 / 짧거나 없으면 -> 줄임
#   None = car3.py 값 사용
BACK_APPROACH_SPEED = None
# 그때 전진 출력. None = car3.py 의 JUNCTION_APPROACH_SPEED (450, w 로 도착할 때와 같은 출력)
#   100 처럼 너무 낮으면 바퀴가 안 돌고 제자리에 서 있음 -> 거리는 시간으로 조절

BACK_TIME_RANGE = (0.0, 1.0)
BACK_SPEED_RANGE = (200, 1500)
# s 입력 허용 범위

MANUAL_TAP_TIME = 0.06
# 수동 회전(m): 키를 한 번 톡 눌렀을 때 도는 시간 (초)
MANUAL_RELEASE_GAP = 0.12
# 수동 회전(m): 키를 누르고 있으면 터미널이 같은 글자를 계속 보냄 (보통 0.03초 간격)
#   이 시간 동안 글자가 안 오면 키를 뗀 것으로 보고 정지
#   누르고 있는데 뚝뚝 끊기면 0.15 ~ 0.2 로 늘림 (대신 뗀 뒤 조금 더 돎)
#   키를 누르고 반복이 시작되기까지 0.3 ~ 0.5초 비는 건 PC 키보드 설정이라 그동안은 잠깐 멈췄다 다시 돎

SETTLE_OBSERVE_TIME = 0.5
# 회전이 끝나고 모터를 멈춘 뒤, 관성으로 더 도는 것까지 센서를 지켜보는 시간 (초)

DRIVE_TIMEOUT = 10.0
# w 로 전진할 때 이 시간 안에 노드에 도착 못 하면 정지 (초)

HEADING_CHECK_TIME = 0.6
# 회전 후 w 로 빠져나갈 때, 교차로 검은 영역을 벗어난 뒤 이 시간 동안 라인이 흐르는 방향으로 각도 판단

STEP_SMALL = 0.02
STEP_BIG = 0.04
# 추천 시간 조정 폭: 조금 벗어남(6/3) / 많이 벗어남(4/1)

TIME_RANGE = (0.10, 2.00)
SPEED_RANGE = (300, 3000)
BIAS_RANGE = (-500, 500)
# 입력 허용 범위

LOG_DIR_FALLBACK = os.path.expanduser("~/car_logs")
# car3.py 의 logs 폴더에 못 쓰면 (권한 문제 등) 여기에 저장


# ==========================================
# 판단 / 표시 보조 함수
# ==========================================
# 센서값 (REVERSE_SENSOR 보정 후)  4 = 왼쪽, 2 = 가운데, 1 = 오른쪽
#   좌회전: 너무 돌면 새 라인이 오른쪽(1/3), 덜 돌면 왼쪽(4/6)
#   우회전: 너무 돌면 새 라인이 왼쪽(4/6), 덜 돌면 오른쪽(1/3)
#   (회전 직후 센서 위치로 봐도, 빠져나가면서 라인이 흐르는 방향으로 봐도 같은 규칙)


def judge(direction, ir):
    """(판단 문구, 시간 조정량). 조정량 None = 판단 불가"""

    if ir == 2:
        return "딱 맞음", 0.0

    if direction == "LEFT":
        over = {3: STEP_SMALL, 1: STEP_BIG}
        under = {6: STEP_SMALL, 4: STEP_BIG}
    else:
        over = {6: STEP_SMALL, 4: STEP_BIG}
        under = {3: STEP_SMALL, 1: STEP_BIG}

    if ir in over:
        return ("조금" if ir in (3, 6) else "많이") + " 너무 돎", -over[ir]

    if ir in under:
        return ("조금" if ir in (3, 6) else "많이") + " 덜 돎", under[ir]

    if ir == 0:
        return "라인 안 보임", None

    if ir == 7:
        return "교차로 검은 영역 위", None

    return f"센서값 {ir}", None


def compress(values, step=None):
    """[(t, ir), ...] -> '7(0.10) 0(0.32) 4(0.04) ...'  각 값이 이어진 시간"""

    if not values:
        return "-"

    step = car3.SENSOR_INTERVAL if step is None else step
    parts = []
    start_t, cur = values[0]

    for t, ir in values[1:]:
        if ir != cur:
            parts.append(f"{cur}({t - start_t:.2f})")
            start_t, cur = t, ir

    parts.append(f"{cur}({values[-1][0] - start_t + step:.2f})")
    return " ".join(parts)


def where(ir):
    return {
        7: "센서가 교차로 검은 영역 위 = car3 실제 주행과 같은 위치",
        2: "센서가 앞쪽 라인 가운데 위",
        0: "센서 밑에 라인 없음",
    }.get(ir, f"센서값 {ir}")


def open_result_file():

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    name = f"turn_test_{stamp}.log"

    folder = car3.LOG_DIR
    if not os.path.isabs(folder):
        folder = os.path.join(os.path.dirname(os.path.abspath(car3.__file__)), folder)

    for d in (folder, LOG_DIR_FALLBACK):
        try:
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, name)
            return open(path, "w", encoding="utf-8", buffering=1), path
        except OSError:
            continue

    return None, None


def missing_reverse_parts():
    """x(후진)에 필요한 car3.py 의 설정 / 함수 중 없는 것"""

    names = ["ST_R_EXIT", "REVERSE_STATES", "REVERSE_JUNCTION_APPROACH_TIME", "JUNCTION_APPROACH_SPEED"]
    missing = [n for n in names if not hasattr(car3, n)]

    for n in ("start_reverse", "start_reverse_exit", "reverse_step", "reverse_exit_step"):
        if not hasattr(car3.Car, n):
            missing.append(n)

    return missing


def user_pressed_enter():
    """움직이는 중에 엔터를 눌렀는지 (터미널일 때만)"""

    if not sys.stdin.isatty():
        return False

    readable, _, _ = select.select([sys.stdin], [], [], 0)

    if readable:
        sys.stdin.readline()
        return True

    return False


# ==========================================
# 테스트 본체
# ==========================================


class TurnTester:

    def __init__(self):

        self.car = car3.Car()

        try:
            self.car.battery = car3.BatteryMonitor()
        except Exception as e:
            print(f"[BATTERY] ADC 연결 실패 ({e}) -> 배율 x1.00", flush=True)

        # 입력/표시하는 값 = car3.py 에 적는 값 (기준 전압 기준)
        def pick(value, car3_value):
            return car3_value if value is None else value

        self.times = {
            "LEFT": pick(START_LEFT_TIME, car3.LEFT_90_TIME),
            "RIGHT": pick(START_RIGHT_TIME, car3.RIGHT_90_TIME),
        }
        self.speed = pick(START_TURN_SPEED, car3.POWER_BASE["JUNCTION_TURN_SPEED"])
        self.bias = pick(START_TURN_BIAS, car3.POWER_BASE["JUNCTION_TURN_FORWARD_BIAS"])

        # s (후진 도착) 위치 맞춤 전진
        self.back_time = pick(BACK_APPROACH_TIME, getattr(car3, "REVERSE_JUNCTION_APPROACH_TIME", 0.35))
        self.back_speed = pick(
            BACK_APPROACH_SPEED, car3.POWER_BASE["JUNCTION_APPROACH_SPEED"]
        )

        self.last_cmd = None
        self.pending_turn = None
        # 마지막 회전 결과 (다음 w 로 빠져나갈 때 각도 판단을 여기에 채움)

        self.results = []
        self.fh, self.log_path = open_result_file()

        self.term_saved = None
        if sys.stdin.isatty():
            try:
                self.term_saved = termios.tcgetattr(sys.stdin.fileno())
            except termios.error:
                pass
        # 시작할 때 터미널 설정. 수동 회전 중 오류가 나도 원래대로 되돌림

        self.car.hold_after_turn = True
        # 회전 + 맞추기 후 탈출하지 않고 노드에서 대기 (다음 w 로 탈출)

        original_log = car3.log

        def log_to_file_too(message, detail=False):
            original_log(message, detail)
            if self.fh is not None and not detail:
                self.fh.write(message + "\n")

        car3.log = log_to_file_too
        # car3 가 찍는 [회전] / [교차로 대기] 같은 메시지도 결과 파일에 남김

    # ---------- 출력 ----------

    def write(self, text=""):

        print(text, flush=True)

        if self.fh is not None:
            self.fh.write(text + "\n")

    # ---------- 배터리 / 설정 ----------

    def measure_battery(self):

        self.car.measure_battery_startup()

        if self.car.battery_v is None:
            return "배터리 측정 안 됨 (x1.00)"

        return f"배터리 {self.car.battery_v:.2f}V -> x{self.car.power_scale:.2f} (기준 {car3.POWER_REF_VOLTAGE}V)"

    def apply_settings(self):
        """입력한 회전 속도 / 전진 보정 / 시간을 car3 설정에 넣고 배율 다시 적용"""

        car3.POWER_BASE["JUNCTION_TURN_SPEED"] = self.speed
        car3.POWER_BASE["JUNCTION_TURN_FORWARD_BIAS"] = self.bias
        car3.apply_power_scale(self.car.power_scale)

        car3.LEFT_90_TIME = self.times["LEFT"]
        car3.RIGHT_90_TIME = self.times["RIGHT"]

    # ---------- car3 상태 머신 한 주기 ----------

    def step(self, now):

        car = self.car
        car.raw = car.infrared.read_all_infrared()
        car.ir = car3.correct_ir(car.raw)

        s = car.state

        if s in car3.FOLLOW_STATES:
            car.follow_step(car.ir, now)
        elif s == car3.ST_J_VERIFY:
            car.verify_junction(car.ir, now)
        elif s == car3.ST_J_APPROACH:
            car.approach_step(now)
        elif s == car3.ST_J_EXIT:
            car.exit_step(car.ir, now)
        elif s == car3.ST_J_TURN:
            car.turn_step(now)
        elif ST_J_SETTLE is not None and s == ST_J_SETTLE:
            car.settle_step(now)
        elif HAS_ALIGN and s == ST_J_ALIGN:
            car.align_step(car.ir, now)
        elif s in getattr(car3, "REVERSE_STATES", ()):
            car.reverse_step(car.ir, now)
        elif s == getattr(car3, "ST_R_EXIT", None):
            car.reverse_exit_step(car.ir, now)

        return car.ir

    def drive_loop(self):
        """car3 상태 머신을 노드 도착(J_HOLD) / 정지까지 돌림 -> (센서 기록, 멈춘 이유 또는 None)"""

        car = self.car

        t0 = time.monotonic()
        trace = []
        stopped_by = None

        while True:

            now = time.monotonic()
            ir = self.step(now)
            trace.append((now - t0, car.state, ir))

            if car.state == car3.ST_J_HOLD:
                break

            if car.state == car3.ST_STOP:
                stopped_by = f"car3 가 멈춤 ({car.action})"
                break

            if now - t0 > DRIVE_TIMEOUT:
                car.stop_all("TEST_TIMEOUT")
                stopped_by = f"{DRIVE_TIMEOUT:g}초 안에 노드에 도착 못 함"
                break

            if user_pressed_enter():
                car.stop_all("TEST_USER_STOP")
                stopped_by = "엔터로 정지"
                break

            time.sleep(car3.SENSOR_INTERVAL)

        car.stop_motor()

        return trace, stopped_by

    def at_node(self):
        """노드 위에 서 있는지 (교차로 대기, 또는 정지 상태인데 센서가 검은 영역 위)"""

        car = self.car

        if car.state == car3.ST_J_HOLD:
            return True

        if car.state == car3.ST_STOP:
            return car3.correct_ir(car.infrared.read_all_infrared()) == 7

        return False

    # ---------- w : 다음 노드까지 ----------

    def run_forward(self):

        car = self.car

        print("1초 동안 배터리 측정 후 출발 (움직이는 중 엔터 = 정지)...", flush=True)
        battery_text = self.measure_battery()
        self.apply_settings()

        from_node = car.state == car3.ST_J_HOLD
        after_turn = from_node and self.pending_turn is not None

        if from_node:
            car.start_exit(after_turn=after_turn)
            # 노드에서 출발: car3 의 교차로 탈출과 같음 (회전 직후면 회전 후 탈출)
        else:
            car.junction_armed = True
            car.rearm_since = None
            car.start_follow()
            car.start_boost()

        trace, stopped_by = self.drive_loop()

        # ---------- 결과 ----------
        self.write("")
        start = (
            "노드에서 출발" + (" (회전 직후)" if after_turn else "")
            if from_node
            else "라인 위에서 출발"
        )
        self.write(f"[w] {start} | {battery_text}")
        self.write(f"  주행 센서 : {compress([(t, ir) for t, _, ir in trace])}")

        if after_turn:
            self.check_heading(trace)

        if stopped_by:
            self.write(f"  정지: {stopped_by}")
        else:
            hold_ir = car3.correct_ir(car.infrared.read_all_infrared())
            self.write(
                f"  노드 도착 {trace[-1][0]:.2f}초, 멈춘 위치 IR={hold_ir} ({where(hold_ir)})"
            )
            self.write("  -> a / d 로 회전")

    def check_heading(self, trace):
        """
        회전 직후 노드를 빠져나갈 때: 검은 영역(7)을 벗어난 뒤 처음 보이는 조향 방향으로 실제 각도 판단.
        정확히 90도면 라인이 가운데(2)로 들어오고, 각도가 틀어졌으면 한쪽으로 흐름
        """

        turn = self.pending_turn
        self.pending_turn = None

        left_black = None
        seen = []

        for t, state, ir in trace:

            if left_black is None:
                if ir != 7 and t > 0.05:
                    left_black = t
                else:
                    continue

            if t - left_black > HEADING_CHECK_TIME:
                break

            seen.append((t, ir))

        side = [ir for _, ir in seen if ir in (1, 3, 4, 6)]

        if not seen:
            verdict, delta = "판단 불가 (검은 영역을 못 벗어남)", None
        elif not side:
            verdict, delta = (
                ("딱 맞음 (라인이 가운데로 들어옴)", 0.0)
                if 2 in [ir for _, ir in seen]
                else ("판단 불가 (라인 안 보임)", None)
            )
        else:
            verdict, delta = judge(turn["dir"], side[0])

        self.write(
            f"  회전 후 각도 확인 (빠져나가며 {HEADING_CHECK_TIME:g}초): {compress(seen)} -> {verdict}"
        )

        turn["heading"] = verdict
        turn["heading_delta"] = delta

        if delta and delta < 0:
            self.write(
                "  (맞추기 후에도 너무 돈 상태: 자주 이러면 ALIGN_SPEED 를 낮추거나 전진 보정을 0 으로)"
            )
        elif delta and delta > 0:
            self.write(
                "  (맞추기 후에도 덜 돈 상태: 자주 이러면 ALIGN_SPEED 를 조금 올림)"
            )

    # ---------- s : 뒤쪽 노드까지 후진 ----------

    def run_reverse(self):
        """
        car3.py 의 x 와 같은 동작.
          노드 위   : 노드를 후진으로 지나서 뒤쪽 라인을 찾고 -> 라인 따라 후진
          라인 위   : 바로 라인 따라 후진
        -> 교차로(7) 를 보면 정지 -> 확인 -> back_time 동안 전진해서 노드 위에 맞추고 대기
        """

        car = self.car

        print("1초 동안 배터리 측정 후 후진 (움직이는 중 엔터 = 정지)...", flush=True)
        battery_text = self.measure_battery()
        self.apply_settings()

        # 위치 맞춤 전진: 이번 후진에만 적용 (w 로 도착할 때의 위치 맞춤 출력은 그대로)
        approach_base = car3.POWER_BASE["JUNCTION_APPROACH_SPEED"]
        car3.POWER_BASE["JUNCTION_APPROACH_SPEED"] = self.back_speed
        car3.apply_power_scale(car.power_scale)
        car3.REVERSE_JUNCTION_APPROACH_TIME = self.back_time
        actual_back_speed = car3.JUNCTION_APPROACH_SPEED

        if self.pending_turn is not None:
            self.pending_turn["heading"] = "판단 안 함 (후진함)"
            self.pending_turn = None
            # 회전 직후 각도 판단은 w 로 빠져나갈 때만

        from_node = self.at_node()

        try:

            if from_node:
                car.start_reverse_exit()
            else:
                car.junction_armed = True
                car.rearm_since = None
                car.start_reverse()
                car.start_boost()

            trace, stopped_by = self.drive_loop()

        finally:

            car3.POWER_BASE["JUNCTION_APPROACH_SPEED"] = approach_base
            car3.apply_power_scale(car.power_scale)

        # ---------- 결과 ----------
        self.write("")
        start = "노드에서 후진 출발" if from_node else "라인 위에서 후진 출발"
        self.write(
            f"[x] {start} | 위치 맞춤 전진 {self.back_time:.2f}초 x 출력 {self.back_speed}"
            f" (실제 {actual_back_speed}) | {battery_text}"
        )
        self.write(f"  주행 센서 : {compress([(t, ir) for t, _, ir in trace])}")

        if stopped_by:
            self.write(f"  정지: {stopped_by}")
            if "REVERSE_EXIT_NO_LINE" in stopped_by:
                self.write(
                    "  (노드 뒤쪽에 라인이 없거나, 회전한 각도가 많이 틀어져서 뒤쪽 라인을 못 찾음)"
                )
            elif "REVERSE_LINE_LOST" in stopped_by:
                self.write("  (후진 중 라인을 놓침. 후진은 라인을 찾으러 돌지 않음)")
            return

        hold_ir = car3.correct_ir(car.infrared.read_all_infrared())
        self.write(
            f"  노드 도착 {trace[-1][0]:.2f}초 (후진 -> 교차로 보고 정지 -> 전진 {self.back_time:.2f}초),"
            f" 멈춘 위치 IR={hold_ir} ({where(hold_ir)})"
        )
        self.write("  -> a / d 로 회전")
        self.write(
            "  (위치 확인: 여기서 w 로 출발하면 '주행 센서' 맨 앞 7(..초) 가 나옴."
            " w 로 도착한 뒤 w 로 출발할 때보다 길면 x 시간 늘리고, 짧거나 없으면 줄임)"
        )

    # ---------- a / d : 회전 ----------

    def run_turn(self, direction):

        car = self.car

        if car.state != car3.ST_J_HOLD:
            self.write(
                "  (참고) 노드에서 멈춘 상태가 아님 - w 로 노드까지 간 뒤 회전해야 실제 주행과 같은 위치"
            )

        print(
            "1초 동안 배터리 측정 후 회전 (손 떼세요, 움직이는 중 엔터 = 정지)...",
            flush=True,
        )
        battery_text = self.measure_battery()
        self.apply_settings()

        actual_speed = car3.JUNCTION_TURN_SPEED
        actual_bias = car3.JUNCTION_TURN_FORWARD_BIAS
        turn_time = self.times[direction]

        start_ir = car3.correct_ir(car.infrared.read_all_infrared())

        no = len(self.results) + 1
        name = "좌회전" if direction == "LEFT" else "우회전"

        self.write("")
        self.write(
            f"[{no}번째] {name} {turn_time:.2f}초 / 속도 {self.speed} (실제 {actual_speed})"
            f" / 전진 보정 {self.bias} (실제 {actual_bias}) | {battery_text}"
        )
        self.write(f"  회전 시작 위치 IR={start_ir} ({where(start_ir)})")

        # ---------- 회전 -> 안정화 -> 맞추기 (car3.py 와 같은 함수) ----------
        samples = {car3.ST_J_TURN: [], ST_J_ALIGN: []}
        t0 = time.monotonic()

        car.set_state(car3.ST_J_HOLD)
        car.start_turn(direction)

        while car.state in (car3.ST_J_TURN, ST_J_SETTLE, ST_J_ALIGN):

            now = time.monotonic()
            state = car.state
            ir = self.step(now)

            if state in samples:
                samples[state].append((now - t0, ir))

            if user_pressed_enter():
                car.stop_all("TEST_USER_STOP")
                self.write("  정지: 엔터")
                break

            time.sleep(car3.SENSOR_INTERVAL)

        car.stop_motor()
        # 여기까지 오면 car3 가 [회전] 요약 한 줄을 찍음

        # ---------- 멈춘 뒤 관성 확인 ----------
        settle = []
        t1 = time.monotonic()

        while time.monotonic() - t1 < SETTLE_OBSERVE_TIME:
            settle.append(
                (
                    time.monotonic() - t0,
                    car3.correct_ir(car.infrared.read_all_infrared()),
                )
            )
            time.sleep(car3.SENSOR_INTERVAL)

        ir_final = settle[-1][1] if settle else car.ir

        if car.state != car3.ST_STOP:
            car.set_state(car3.ST_J_HOLD)

        verdict, _ = judge(direction, ir_final)

        self.write(f"  회전 중 센서   : {compress(samples[car3.ST_J_TURN])}")
        if HAS_ALIGN:
            self.write(f"  맞추기 중 센서 : {compress(samples[ST_J_ALIGN])}")
        else:
            self.write("  맞추기 중 센서 : (이 car3.py 에는 회전 후 맞추기가 없음)")
        self.write(f"  멈춘 뒤 센서   : {compress(settle)}  -> 센서 위치: {verdict}")

        # ---------- 회전 시간 평가 ----------
        end = getattr(car, "turn_end", "") or ""
        align = getattr(car, "align_result", "") or "-"

        if end.startswith("EARLY"):
            hint = "회전 시간 충분 (새 라인을 보고 일찍 멈춤)"
        elif align.startswith("필요 없음"):
            hint = "회전 시간 딱 맞음"
        elif align.startswith("덜 돎"):
            hint = "회전 시간이 짧은 편 (맞추기로 보정됨). 자주 이러면 시간 +0.05"
        elif align.startswith("너무 돎"):
            hint = "회전 시간이 긴 편 (맞추기로 보정됨). 자주 이러면 시간 -0.05"
        else:
            hint = "-"

        self.write(f"  평가: {hint}")
        self.write("  -> w 로 빠져나가면 실제 각도를 판단함")

        result = {
            "no": no,
            "dir": direction,
            "time": turn_time,
            "speed": self.speed,
            "bias": self.bias,
            "volt": self.car.battery_v,
            "start_ir": start_ir,
            "ir_final": ir_final,
            "elapsed": getattr(car, "turn_elapsed", turn_time),
            "end": end,
            "align": align,
            "settle": verdict,
            "heading": "-",
            "heading_delta": None,
        }

        self.results.append(result)
        self.pending_turn = result

    # ---------- m : 수동 회전 (누르고 있는 동안 회전) ----------

    def run_manual(self, speed=None):
        """
        a / d 를 누르고 있는 동안 회전, 떼면 정지. 엔터 = 끝.
        터미널은 키를 뗐다는 신호를 안 보내므로, 같은 글자가 MANUAL_RELEASE_GAP 동안 안 오면 뗀 것으로 봄.
        회전 직후에 쓰면 그 회전을 손으로 보정한 것으로, 아니면 새 수동 회전으로 기록.
        """

        car = self.car

        if not sys.stdin.isatty():
            print("수동 회전은 터미널(SSH 등)에서 실행할 때만 됨", flush=True)
            return

        speed = self.speed if speed is None else speed

        fd = sys.stdin.fileno()
        old_term = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        # 지금부터 엔터 없이 글자 하나씩 받고, 누른 키는 화면에 안 찍힘 (Ctrl+C 는 그대로 동작)

        try:
            print("1초 동안 배터리 측정... (아직 누르지 마세요)", flush=True)
            battery_text = self.measure_battery()
            self.apply_settings()
        except BaseException:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
            raise

        actual_speed = car3.scale_value(speed, car.power_scale)
        actual_bias = car3.JUNCTION_TURN_FORWARD_BIAS

        start_ir = car3.correct_ir(car.infrared.read_all_infrared())
        fixing = self.pending_turn
        # 방금 한 회전 (있으면 그 회전의 보정)

        self.write("")
        self.write(
            f"[수동 회전] 속도 {speed} (실제 {actual_speed}) / 전진 보정 {self.bias} (실제 {actual_bias})"
            f" | {battery_text}"
        )
        self.write(f"  시작 위치 IR={start_ir} ({where(start_ir)})")
        termios.tcflush(fd, termios.TCIFLUSH)
        # 배터리 재는 동안 미리 누른 키는 버림
        print(
            "  준비됨: a / d 를 누르고 있는 동안 회전, 떼면 정지 (톡 누르면 조금). 엔터 = 끝",
            flush=True,
        )

        totals = {"LEFT": 0.0, "RIGHT": 0.0}
        active = None
        on_since = 0.0
        until = 0.0

        def motor_on(direction):
            sign = -1 if direction == "LEFT" else 1
            car.move_sides(
                sign * actual_speed + actual_bias, -sign * actual_speed + actual_bias
            )

        def motor_off(now):
            nonlocal active
            car.stop_motor()
            totals[active] += now - on_since
            active = None

        last_show = 0.0

        try:

            done = False

            while not done:

                readable, _, _ = select.select([fd], [], [], car3.SENSOR_INTERVAL)
                now = time.monotonic()

                if readable:

                    for ch in os.read(fd, 64).decode(errors="ignore").lower():

                        if ch in ("\n", "\r"):
                            done = True
                            break

                        if ch not in ("a", "d"):
                            continue

                        direction = "LEFT" if ch == "a" else "RIGHT"

                        if active is not None and active != direction:
                            motor_off(now)
                            # 반대 방향 키 -> 멈추고 바로 반대로

                        if active is None:
                            active = direction
                            on_since = now
                            until = now + MANUAL_TAP_TIME
                            motor_on(direction)
                        else:
                            until = max(until, now + MANUAL_RELEASE_GAP)
                            # 누르고 있어서 같은 글자가 또 옴 -> 계속 회전

                if active is not None and (done or now >= until):
                    motor_off(now)

                if now - last_show >= 0.1 or done:
                    last_show = now
                    ir = car3.correct_ir(car.infrared.read_all_infrared())
                    moving = {"LEFT": "<- 좌회전 중", "RIGHT": "우회전 중 ->"}.get(
                        active, "정지"
                    )
                    print(
                        f"\r  좌 {totals['LEFT']:.2f}초 / 우 {totals['RIGHT']:.2f}초 | IR={ir} | {moving}\033[K",
                        end="",
                        flush=True,
                    )

        finally:

            car.stop_motor()
            termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
            termios.tcflush(fd, termios.TCIFLUSH)
            # 누르고 있던 키의 남은 글자가 다음 명령으로 들어가지 않게 버림
            print("", flush=True)

        left, right = totals["LEFT"], totals["RIGHT"]

        if left == 0 and right == 0:
            self.write("  회전 안 함")
            return

        # ---------- 멈춘 뒤 관성 확인 ----------
        settle = []
        t1 = time.monotonic()

        while time.monotonic() - t1 < SETTLE_OBSERVE_TIME:
            settle.append(
                (
                    time.monotonic() - t1,
                    car3.correct_ir(car.infrared.read_all_infrared()),
                )
            )
            time.sleep(car3.SENSOR_INTERVAL)

        ir_final = settle[-1][1]
        pressed = f"좌 {left:.2f}초 / 우 {right:.2f}초"

        if fixing is not None:

            verdict, _ = judge(fixing["dir"], ir_final)
            fixing["manual"] = pressed

            self.write(f"  {fixing['no']}번째 회전을 손으로 보정: {pressed}")
            self.write(f"  멈춘 뒤 센서 : {compress(settle)}  -> 센서 위치: {verdict}")
            self.write("  -> w 로 빠져나가면 보정한 뒤의 각도를 판단함")
            return

        direction = "LEFT" if left >= right else "RIGHT"
        net = abs(left - right)
        verdict, _ = judge(direction, ir_final)
        no = len(self.results) + 1

        self.write(
            f"  [{no}번째] 수동 {'좌' if direction == 'LEFT' else '우'}회전: {pressed} (합계 {net:.2f}초)"
        )
        self.write(f"  멈춘 뒤 센서 : {compress(settle)}  -> 센서 위치: {verdict}")
        self.write(
            "  (누른 시간은 참고용: 누르기 시작할 때 잠깐 멈췄다 다시 돌아서 a / d 시간과 딱 같지는 않음)"
        )
        self.write("  -> w 로 빠져나가면 실제 각도를 판단함")

        result = {
            "no": no,
            "dir": direction,
            "time": net,
            "speed": speed,
            "bias": self.bias,
            "volt": self.car.battery_v,
            "start_ir": start_ir,
            "ir_final": ir_final,
            "elapsed": net,
            "end": "MANUAL",
            "align": pressed,
            "settle": verdict,
            "heading": "-",
            "heading_delta": None,
        }

        self.results.append(result)
        self.pending_turn = result

    # ---------- 결과 표 ----------

    def print_table(self):

        if not self.results:
            self.write("아직 회전 결과 없음")
            return

        self.write("")
        self.write(
            " #  방향 설정  실제   속도  보정  전압   시작IR  끝난 이유      맞추기 / 빠져나갈 때 각도"
        )
        ends = {
            "TIME": "시간 끝",
            "EARLY_CENTER": "일찍(가운데)",
            "EARLY_PASSED": "일찍(지나침)",
            "MANUAL": "수동(누름)",
        }
        for r in self.results:
            name = "좌" if r["dir"] == "LEFT" else "우"
            volt = f"{r['volt']:.2f}V" if r["volt"] else "  -  "
            fixed = f" (손 보정 {r['manual']})" if r.get("manual") else ""
            self.write(
                f"{r['no']:>2}  {name}   {r['time']:.2f}  {r['elapsed']:.2f}  {r['speed']:>4}  {r['bias']:>4}  {volt}"
                f"   {r['start_ir']}     {ends.get(r['end'], r['end']):<12}  {r['align']} / {r['heading']}{fixed}"
            )

    def print_final(self):

        self.print_table()
        self.write("")
        self.write("car3.py 에 넣을 값 (마지막으로 쓴 값):")
        self.write(f"  LEFT_90_TIME = {self.times['LEFT']:.2f}")
        self.write(f"  RIGHT_90_TIME = {self.times['RIGHT']:.2f}")
        self.write(f"  JUNCTION_TURN_SPEED = {self.speed}")
        self.write(f"  JUNCTION_TURN_FORWARD_BIAS = {self.bias}")
        self.write(
            f"  REVERSE_JUNCTION_APPROACH_TIME = {self.back_time:.2f}  (x 후진 도착 후 전진 시간)"
        )
        if self.car.battery_v is not None:
            self.write(
                f"  POWER_REF_VOLTAGE = {car3.POWER_REF_VOLTAGE}  (이번 테스트 배터리 {self.car.battery_v:.2f}V)"
            )

    # ---------- 명령 ----------

    def handle(self, line):
        """명령 1줄 처리. False 반환 시 종료"""

        text = line.strip().lower()

        if text == "" and self.last_cmd is not None:
            text = self.last_cmd

        if text == "":
            print(
                "명령을 입력하세요 (w / x / a / d / a 0.68 / d 0.72 1450 / m / v / r / q)",
                flush=True,
            )
            return True

        parts = text.split()
        cmd = parts[0]

        if cmd == "q":
            return False

        if cmd == "r":
            self.print_table()
            return True

        if cmd == "v":
            print(self.measure_battery(), flush=True)
            return True

        if cmd == "w":
            self.last_cmd = "w"
            self.run_forward()
            return True

        if cmd == "x":

            try:
                if len(parts) >= 2:
                    t = float(parts[1])
                    if not BACK_TIME_RANGE[0] <= t <= BACK_TIME_RANGE[1]:
                        raise ValueError(
                            f"전진 시간은 {BACK_TIME_RANGE[0]} ~ {BACK_TIME_RANGE[1]} 초"
                        )
                    self.back_time = round(t, 3)

                if len(parts) >= 3:
                    sp = int(parts[2])
                    if not BACK_SPEED_RANGE[0] <= sp <= BACK_SPEED_RANGE[1]:
                        raise ValueError(
                            f"전진 출력은 {BACK_SPEED_RANGE[0]} ~ {BACK_SPEED_RANGE[1]}"
                        )
                    self.back_speed = sp

            except ValueError as e:
                print(f"입력 오류: {e}", flush=True)
                return True

            missing = missing_reverse_parts()
            if missing:
                print(f"이 car3.py 에는 후진 기능이 없음 ({', '.join(missing)}) -> x 사용 불가", flush=True)
                return True

            self.last_cmd = "x"
            self.run_reverse()
            return True

        if cmd == "m":

            manual_speed = None

            try:
                if len(parts) >= 2:
                    manual_speed = int(parts[1])
                    if not SPEED_RANGE[0] <= manual_speed <= SPEED_RANGE[1]:
                        raise ValueError(f"속도는 {SPEED_RANGE[0]} ~ {SPEED_RANGE[1]}")

            except ValueError as e:
                print(f"입력 오류: {e}", flush=True)
                return True

            self.last_cmd = text
            self.run_manual(manual_speed)
            return True

        if cmd not in ("a", "d"):
            print(f"모르는 명령: {cmd}  (w / x / a / d / m / v / r / q)", flush=True)
            return True

        direction = "LEFT" if cmd == "a" else "RIGHT"

        try:
            if len(parts) >= 2:
                t = float(parts[1])
                if not TIME_RANGE[0] <= t <= TIME_RANGE[1]:
                    raise ValueError(f"시간은 {TIME_RANGE[0]} ~ {TIME_RANGE[1]} 초")
                self.times[direction] = round(t, 3)

            if len(parts) >= 3:
                s = int(parts[2])
                if not SPEED_RANGE[0] <= s <= SPEED_RANGE[1]:
                    raise ValueError(f"속도는 {SPEED_RANGE[0]} ~ {SPEED_RANGE[1]}")
                self.speed = s

            if len(parts) >= 4:
                b = int(parts[3])
                if not BIAS_RANGE[0] <= b <= BIAS_RANGE[1]:
                    raise ValueError(f"전진 보정은 {BIAS_RANGE[0]} ~ {BIAS_RANGE[1]}")
                self.bias = b

        except ValueError as e:
            print(f"입력 오류: {e}", flush=True)
            return True

        self.last_cmd = cmd
        self.run_turn(direction)
        return True

    def restore_terminal(self):

        if self.term_saved is None:
            return

        try:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self.term_saved)
        except termios.error:
            pass

    def report_error(self, line):
        """명령 처리 중 오류 -> 모터 정지, 오류 내용을 화면 / 결과 파일에 남기고 계속"""

        self.restore_terminal()

        try:
            self.car.stop_all("TEST_ERROR")
        except Exception:
            try:
                self.car.stop_motor()
            except Exception:
                pass

        text = traceback.format_exc()

        print(f"\n[오류] '{line.strip()}' 처리 중 오류 -> 모터 정지. 프로그램은 계속됨", flush=True)
        print(text, flush=True)

        if self.fh is not None:
            self.fh.write(f"\n[오류] '{line.strip()}' 처리 중 오류\n{text}\n")

        print("이 오류 내용(또는 결과 파일)을 보내주세요. 차를 노드 앞 라인 위에 다시 놓고 w 부터", flush=True)

    def close(self):

        self.restore_terminal()

        try:
            self.car.close()
        finally:
            if self.fh is not None:
                self.fh.close()


def main():

    tester = None

    try:

        tester = TurnTester()

        tester.write("====================================")
        tester.write(
            " 교차로 90도 회전 테스트 (v4: 노드까지 전진 -> 회전 -> 센서로 맞추기 / 후진 / 수동 회전)"
        )
        tester.write("====================================")
        tester.write(" " + tester.measure_battery())
        tester.apply_settings()
        tester.write(
            f" 지금 설정: 좌 {tester.times['LEFT']:.2f}초 / 우 {tester.times['RIGHT']:.2f}초"
            f" / 회전 속도 {tester.speed} (실제 {car3.JUNCTION_TURN_SPEED})"
            f" / 전진 보정 {tester.bias} (실제 {car3.JUNCTION_TURN_FORWARD_BIAS})"
        )
        tester.write("====================================")
        tester.write(" 차를 노드 몇 cm 앞 라인 위에 놓고 시작")
        tester.write("   w                : 다음 노드까지 전진 후 정지")
        tester.write(
            f"   x                : 뒤쪽 노드까지 후진 -> 교차로 보면 정지 -> {tester.back_time:.2f}초 전진해서 맞춤"
        )
        tester.write("   x 0.25 / x 0.25 450 : 후진 도착 후 전진 시간 / 출력 바꿔서")
        tester.write("   a / d            : 좌 / 우회전 (지금 설정)")
        tester.write("   a 0.68           : 좌회전 시간 0.68초로")
        tester.write("   d 0.72 1450      : 우회전 0.72초, 회전 속도 1450")
        tester.write("   a 0.85 1500 0    : 시간, 속도, 전진 보정 0 (제자리 회전)")
        tester.write(
            "   m / m 1000       : 수동 회전 (a / d 누르고 있는 동안 회전, 엔터 = 끝)"
        )
        tester.write("   엔터만           : 방금 명령 다시 / 움직이는 중 엔터 = 정지")
        tester.write("   v 배터리 / r 결과표 / q 종료")
        if tester.log_path:
            tester.write(f" 결과 파일: {tester.log_path}")
        tester.write(f" 불러온 car3.py: {os.path.abspath(car3.__file__)}")
        if not HAS_ALIGN:
            tester.write(" [주의] 이 car3.py 는 PC 의 car3.py 보다 예전 버전 (회전 후 맞추기 ALIGN 없음)")
            tester.write("        -> a / d 는 맞추기 없이 정해진 시간만 돎. PC 의 car3.py 를 이 폴더에 복사하는 것을 권장")
        missing = missing_reverse_parts()
        if missing:
            tester.write(f" [주의] 이 car3.py 에는 후진 기능이 없음 ({', '.join(missing)}) -> x 사용 불가")
        tester.write("====================================")

        while True:

            try:
                line = input("\n명령> ")
            except EOFError:
                break

            try:
                if not tester.handle(line):
                    break
            except Exception:
                tester.report_error(line)

        tester.print_final()

    except KeyboardInterrupt:

        print("\n[INTERRUPTED]", flush=True)
        if tester is not None:
            tester.print_final()

    finally:

        if tester is not None:
            tester.close()

        print("[MOTORS STOPPED]", flush=True)


if __name__ == "__main__":
    main()
