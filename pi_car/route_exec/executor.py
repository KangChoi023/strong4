"""
모듈이름: executor
역할:
    control_mqtt가 검증해 대기칸에 넣은 계획을 꺼내, 차의 현재 상태를 보고
    수락할지 거부할지 정하고, 수락하면 첫 행동(start_cmd)을 실행한다.
    교차로를 확인한 순간(J_VERIFY 끝) 다음 행동을 꺼내고 (이때 node_seq +1 보고),
    교차로 중심에 멈추면(J_HOLD) 꺼내 둔 행동을 실행한다.
    네트워크 통신과 모터 제어는 직접 하지 않는다 (각각 control_mqtt, 차 함수가 담당).
주요구성:
    - [상수구역]      : 차 상태 이름, 행동 값, 거부 이유, 논의 중 항목 스위치
    - RouteExecutor   : 판단 로직 (tick / on_junction_confirmed / on_junction / report_state)
    - 모듈 공개 함수   : 기본 인스턴스에 위임 (tick, on_junction_confirmed, on_junction, report_state)
연동모듈:
    - control_mqtt.cmd_receiver (MQTT 규약 v0.6)
        take_pending() -> dict | None   대기칸 계획을 꺼냄
        accept(cmd)                      리스트 교체 (STOP이면 비움)
        reject(cmd, reason)              거부 기록 (상태 보고 last_reject)
        pop_next() -> (node, action) | None
        remaining() -> int
        snapshot() -> dict               node_seq 사용
    - car_control_mqtt.Car
        읽음: state, ir, stopped_at_junction, estop_active
        부름: run_junction_command, start_follow, start_reverse, stop_all, set_state
"""

import logging

# ==========================================================
# [상수구역]
# ==========================================================
# 차 상태 이름 (car.py / car_control_mqtt.py와 같은 문자열, 바뀌면 여기도 바꿀 것)
ST_STOP = "STOP"
ST_DRIVE = "DRIVE"
ST_STEER = "STEER"
ST_J_VERIFY = "J_VERIFY"
ST_J_APPROACH = "J_APPROACH"
ST_J_HOLD = "J_HOLD"
ST_J_TURN = "J_TURN"
ST_J_SETTLE = "J_SETTLE"
ST_J_EXIT = "J_EXIT"            # car_control_mqtt.py(이전 주행 코드)만 사용
ST_J_ALIGN = "J_ALIGN"          # car.py: 교차로에서 직진 팔에 방향 맞춤 (제자리 회전)
ST_J_PRE_TURN = "J_PRE_TURN"    # car.py: 정렬 후 회전 전 잠깐 정지
ST_R_DRIVE = "R_DRIVE"
ST_R_STEER = "R_STEER"
ST_R_EXIT = "R_EXIT"

FORWARD_STATES = (ST_DRIVE, ST_STEER)
REVERSE_STATES = (ST_R_DRIVE, ST_R_STEER)
ENTERING_STATES = (ST_J_VERIFY, ST_J_APPROACH)
TURNING_STATES = (ST_J_ALIGN, ST_J_PRE_TURN, ST_J_TURN, ST_J_SETTLE, ST_J_EXIT, ST_R_EXIT)
# 정렬·회전·탈출 중: 받은 행동은 이 동작이 끝난 뒤 실행 (R4)
# [2026-12-07] car.py(센서 회전 방식)의 J_ALIGN, J_PRE_TURN 추가. J_EXIT는 이전 주행 코드 호환용으로 유지

MOVING_STATES = FORWARD_STATES + REVERSE_STATES + ENTERING_STATES + TURNING_STATES
# 관제에 MOVING으로 보고할 상태. J_HOLD와 STOP은 STOP (명세 5장)

# 행동 값
S, L, R, B, P = "S", "L", "R", "B", "P"
CMD_TYPE_STOP = "STOP"

# 거부 이유 (명세 5장)
REJ_STALE = "STALE_BASE_NODE_SEQ"
REJ_TURN = "TURN_OUTSIDE_JUNCTION"
REJ_ENTRY = "BUSY_JUNCTION_ENTRY"
REJ_NOT_STOPPED = "NOT_STOPPED"

# 논의 중 항목 스위치 (명세 7장 "추가 평가")
B_ONLY_WHEN_STOPPED = False
# False: 기존(A) 달리는 중 B면 즉시 후진 / True: 변경(C) 멈춰 있을 때만 B 수락
# ==========================================================

log = logging.getLogger("route_exec")


class RouteExecutor:
    """
    클래스이름: RouteExecutor
    기능:
        대기 계획의 수락·거부와 행동 실행을 판단한다.
        메인 루프 스레드에서만 호출되므로 락이 필요 없다.
    주요속성:
        rx (object)                 : control_mqtt.cmd_receiver 모듈 또는 같은 함수를 가진 객체
        deferred_cmd (str | None)   : 회전·탈출 중에 받아 끝난 뒤 실행할 start_cmd (R4)
        deferred_stop (bool)        : 회전·탈출 중에 받은 관제 정지(STOP / start_cmd P). 끝난 뒤 정지 (R4와 같은 자리)
        _held (tuple | None)        : 확인 때 꺼내 두고 중심에서 실행할 (노드, 행동)
        b_only_when_stopped (bool)  : 추가 평가 스위치
    주요메서드:
        tick(car)         : 매 루프. 대기 계획 처리 + 보류 행동 실행
        on_junction_confirmed(car) : 교차로 확인 순간(J_VERIFY -> J_APPROACH). 다음 행동을 꺼내 둠
        on_junction(car)  : 교차로 중심에 멈춘 순간(J_HOLD 진입). 꺼내 둔 행동 실행
        report_state(car) : 상태 보고용 "MOVING" / "STOP"
    """

    def __init__(self, rx=None, b_only_when_stopped=None):
        """
        함수이름: __init__
        기능: 실행기를 만든다.
        인자:
            rx (object | None): 수신기. None이면 처음 쓸 때 control_mqtt.cmd_receiver를 불러옴
            b_only_when_stopped (bool | None): None이면 상수 B_ONLY_WHEN_STOPPED 사용
        리턴값: 없음
        """
        self._rx = rx
        self.deferred_cmd = None
        self.deferred_stop = False
        self._clear_held()
        self.b_only_when_stopped = (
            B_ONLY_WHEN_STOPPED if b_only_when_stopped is None else b_only_when_stopped
        )

    @property
    def rx(self):
        if self._rx is None:
            from control_mqtt import cmd_receiver
            # 테스트에서 가짜 수신기를 넣을 수 있도록 실제 모듈은 늦게 불러옴
            self._rx = cmd_receiver
        return self._rx

    # ------------------------------------------------------
    # 차가 부르는 함수
    # ------------------------------------------------------
    def tick(self, car):
        """
        함수이름: tick
        기능: 대기칸에 새 계획이 있으면 처리하고, 회전이 끝났으면 보류 행동을 실행한다.
        인자: car (Car): 차 객체
        리턴값: str | None: 이번에 처리한 결과 (테스트·로그용)
        """
        result = None
        cmd = self.rx.take_pending()

        if cmd is not None:
            result = self._handle(car, cmd)

        self._apply_deferred(car)
        return result

    def on_junction_confirmed(self, car):
        """
        함수이름: on_junction_confirmed
        기능:
            교차로를 확인한 순간(J_VERIFY 끝, 검은색이 JUNCTION_CONFIRM_TIME 이어짐)
            리스트에서 이번 교차로의 행동을 꺼내 둔다. 실행은 중심에 멈춘 뒤 on_junction에서.
            pop_next()가 node_seq를 올리므로 관제에는 이 순간 passed_node가 보고된다.
            이후 중심에 서기 전에 수락한 계획은 다음 교차로부터 적용된다 (꺼내 둔 행동은 유지).
        인자: car (Car): 차 객체 (J_APPROACH로 넘어가기 직전에 불림)
        리턴값: tuple | None: 꺼낸 (노드, 행동), 리스트가 비었으면 None
        """
        item = self.rx.pop_next()
        self._confirmed = True
        self._held = item
        self._held_last = self.rx.remaining() == 0
        # P가 목적지인지는 꺼낸 시점의 리스트로 판단 (중심 전에 새 계획이 와도 그대로)
        log.info("교차로 확인 %s", item)
        return item

    def on_junction(self, car):
        """
        함수이름: on_junction
        기능:
            교차로 중심에 멈춘 순간 이번 행동을 실행한다.
            on_junction_confirmed로 꺼내 둔 행동이 있으면 그것을, 없으면
            (확인 시점 호출을 안 붙인 차) 지금 리스트에서 꺼내 실행한다.
        인자: car (Car): 차 객체 (state가 J_HOLD인 상태로 불림)
        리턴값: tuple | None: 실행한 (노드, 행동), 없으면 None
        """
        if self._confirmed:
            item, last = self._held, self._held_last
        else:
            item = self.rx.pop_next()
            last = self.rx.remaining() == 0
        self._clear_held()

        if item is None:
            log.info("교차로 도착, 실행할 행동 없음 -> 대기")
            # 차는 J_HOLD에 머물고 STOP으로 보고됨
            return None

        node, action = item
        log.info("교차로 %s -> %s", node, action)

        if action == P:
            car.stop_all("ARRIVED" if last else "PLAN_STOP")
            # 리스트 마지막의 P는 목적지 도착, 중간의 P는 관제가 시킨 정지
        else:
            car.run_junction_command(action)

        return item

    def report_state(self, car):
        """
        함수이름: report_state
        기능: 관제에 보고할 상태를 만든다. 비상정지가 최우선.
        인자: car (Car): 차 객체
        리턴값: str: "MOVING" | "STOP"
        """
        if getattr(car, "estop_active", False):
            return "STOP"

        if car.state in MOVING_STATES:
            return "MOVING"

        return "STOP"

    # ------------------------------------------------------
    # 내부 판단
    # ------------------------------------------------------
    def _handle(self, car, cmd):
        """
        함수이름: _handle
        기능: 대기 계획 하나를 수락하거나 거부한다 (명세 2장 그림 2).
        인자: car (Car), cmd (dict): take_pending() 결과
        리턴값: str: 수락이면 실행 결과(EXEC/CONTINUE/DEFERRED/OK), 거부면 거부 이유
        """
        start = cmd.get("start_cmd")

        if cmd.get("cmd_type") == CMD_TYPE_STOP:
            self.rx.accept(cmd)
            self._stop(car)
            # STOP은 기준 번호와 상관없이 항상 수락 (안전 우선)
            return "OK"

        node_seq = self.rx.snapshot().get("node_seq", 0)
        stale = cmd.get("base_node_seq") != node_seq
        # 관제가 계산하는 사이 차가 교차로를 더 지남 (항목 2)

        if start == P:
            self._stop(car)
            # 멈추라는 뜻은 기준 번호와 상관없이 따름 (안전 우선)

            if stale:
                return self._reject(cmd, REJ_STALE)
                # 리스트는 어긋난 위치 기준이라 받지 않음 -> 기존 리스트 보관, 관제가 재계산

            self.rx.accept(cmd)
            return "OK"

        if stale:
            return self._reject(cmd, REJ_STALE)

        reason = self._check_start(car, start)

        if reason is not None:
            return self._reject(cmd, reason)

        self.rx.accept(cmd)
        self.deferred_cmd = None
        self.deferred_stop = False
        # 새 계획을 받으면 이전 계획의 보류 행동·보류 정지는 버림 (나중 명령이 우선)
        return self._apply_start(car, start)

    def _reject(self, cmd, reason):
        """
        함수이름: _reject
        기능: 거부를 기록한다. 리스트는 건드리지 않으므로 차는 기존 계획으로 계속 간다.
        인자: cmd (dict), reason (str)
        리턴값: str: 거부 이유
        """
        log.warning("계획 %s 거부: %s", cmd.get("plan_id"), reason)
        self.rx.reject(cmd, reason)
        # 상태 보고 last_reject로 관제에 바로 알려짐 (항목 5)
        return reason

    def _stop(self, car):
        """
        함수이름: _stop
        기능: 관제 정지 명령으로 차를 세우고 보류 행동을 버린다.
              [2026-12-09] 정렬·회전·탈출 중(TURNING_STATES)이면 바로 세우지 않고 보류했다가,
              그 동작이 끝나 섹터 주행으로 넘어가는 순간 세운다 (회전 도중 비스듬히 멈추지 않게).
        인자: car (Car)
        리턴값: 없음
        """
        self.deferred_cmd = None
        self._clear_held()
        # 중심에 가기 전에 멈추므로 꺼내 둔 행동도 버림

        if car.state in TURNING_STATES:
            self.deferred_stop = True
            log.info("회전·탈출 중 관제 정지 -> 끝난 뒤 정지 (state=%s)", car.state)
            return

        self.deferred_stop = False

        if car.state != ST_STOP:
            car.stop_all("NET_STOP")

    def _clear_held(self):
        """
        함수이름: _clear_held
        기능: 확인 때 꺼내 둔 행동을 비운다.
        인자: 없음
        리턴값: 없음
        """
        self._confirmed = False
        self._held = None
        self._held_last = False

    def _is_stopped(self, car):
        return car.state in (ST_STOP, ST_J_HOLD) or getattr(car, "estop_active", False)
        # 비상정지 중에는 상태 이름이 DRIVE로 남아 있을 수 있어 별도로 확인

    def _at_junction(self, car):
        """
        함수이름: _at_junction
        기능: 교차로 위에 서 있어 L/R 회전이 가능한지 판단한다.
        인자: car (Car)
        리턴값: bool
        """
        if car.state == ST_J_HOLD:
            return True

        if car.state == ST_STOP:
            return bool(getattr(car, "stopped_at_junction", False)) or car.ir == 7
            # 출발 전 N1처럼 처음부터 교차로 위에 놓인 경우는 센서값 7로 판단

        return False

    def _check_start(self, car, cmd):
        """
        함수이름: _check_start
        기능: start_cmd를 지금 상태에서 실행할 수 있는지 판단표로 확인한다.
        인자: car (Car), cmd (str): S/L/R/B
        리턴값: str | None: 거부 이유, 가능하면 None
        """
        if cmd in (L, R) and not self._at_junction(car):
            return REJ_TURN
            # R3: 교차로 위가 아니면 회전 불가

        if cmd == B and car.state in ENTERING_STATES:
            return REJ_ENTRY
            # 교차로 진입 동작을 끊고 후진하면 위치가 꼬임

        if cmd == B and self.b_only_when_stopped and not self._is_stopped(car):
            return REJ_NOT_STOPPED
            # 추가 평가 C: 이미 다시 달리고 있으면 길이 열렸다는 뜻

        return None

    def _apply_start(self, car, cmd):
        """
        함수이름: _apply_start
        기능: 수락한 start_cmd를 실행한다 (R1). 회전·탈출 중이면 보류한다 (R4).
        인자: car (Car), cmd (str): S/L/R/B
        리턴값: str: EXEC(바로 실행) / CONTINUE(하던 동작 유지) / DEFERRED(끝나고 실행)
        """
        if car.state in TURNING_STATES:
            self.deferred_cmd = cmd
            return "DEFERRED"

        if self._at_junction(car):
            car.set_state(ST_J_HOLD)
            # 정지 상태여도 교차로 대기와 같게 취급해 같은 동작 함수 사용

            car.run_junction_command(cmd)
            return "EXEC"

        if car.state == ST_STOP or (car.state in FORWARD_STATES and getattr(car, "estop_active", False)):
            if cmd == B:
                car.start_reverse()
                return "EXEC"

            if car.state == ST_STOP:
                car.junction_armed = True
                car.rearm_since = None
                car.start_follow()
                return "EXEC"

            return "CONTINUE"
            # 비상정지 중 S: 비상정지가 풀리면 차가 스스로 이어서 감

        if car.state in FORWARD_STATES + ENTERING_STATES:
            if cmd == B:
                car.start_reverse()
                return "EXEC"

            return "CONTINUE"

        if car.state in REVERSE_STATES:
            if cmd == S:
                car.start_follow()
                return "EXEC"

            return "CONTINUE"

        return "CONTINUE"

    def _apply_deferred(self, car):
        """
        함수이름: _apply_deferred
        기능: 회전·탈출이 끝나 섹터 주행으로 돌아오면 보류해 둔 정지 또는 행동을 실행한다 (R4).
              보류 정지가 있으면 정지가 우선이다.
        인자: car (Car)
        리턴값: 없음
        """
        if car.state in TURNING_STATES:
            return

        if self.deferred_stop:
            self.deferred_stop = False
            self.deferred_cmd = None
            log.info("보류 정지 실행 (state=%s)", car.state)
            if car.state != ST_STOP:
                car.stop_all("NET_STOP")
                # 회전 시간 초과 등으로 이미 STOP 이면 그대로
            return

        if self.deferred_cmd is None:
            return

        cmd = self.deferred_cmd
        self.deferred_cmd = None
        log.info("보류 행동 실행: %s -> %s", cmd, self._apply_start(car, cmd))


# ==========================================================
# 모듈 공개 함수 (기본 인스턴스 하나에 위임)
# ==========================================================
_executor = RouteExecutor()


def tick(car):
    """
    함수이름: tick
    기능: 기본 실행기로 대기 계획 처리 + 보류 행동 실행 (메인 루프에서 매 주기 호출).
    인자: car (Car)
    리턴값: str | None
    """
    return _executor.tick(car)


def on_junction_confirmed(car):
    """
    함수이름: on_junction_confirmed
    기능: 기본 실행기로 교차로 확인 처리 ([JUNCTION CONFIRMED] 직후,
          start_approach 전에 호출). 이 순간 node_seq +1이 보고된다.
    인자: car (Car)
    리턴값: tuple | None
    """
    return _executor.on_junction_confirmed(car)


def on_junction(car):
    """
    함수이름: on_junction
    기능: 기본 실행기로 교차로 중심 정지 처리 (approach_step 끝에서 호출).
    인자: car (Car)
    리턴값: tuple | None
    """
    return _executor.on_junction(car)


def report_state(car):
    """
    함수이름: report_state
    기능: 상태 보고용 값. status_reporter.start(state_getter=lambda: report_state(car))로 연결.
    인자: car (Car)
    리턴값: str: "MOVING" | "STOP"
    """
    return _executor.report_state(car)
