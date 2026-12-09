"""
모듈이름: test_executor
역할: route_exec 실행 규칙 검증 (차·브로커 없이 실행)
주요구성:
    - FakeReceiver : control_mqtt v0.6 API를 흉내 (take_pending/accept/reject/pop_next/remaining/snapshot)
    - FakeCar      : 차 상태와 동작 함수 호출을 흉내 (원본 함수가 바꾸는 상태 이름 그대로)
    - test_*       : 명세 v0.6 판단표, 교차로 도착, 상태 판정, 추가 평가 스위치
연동모듈: route_exec.executor
실행: car 폴더에서 python -m pytest route_exec/tests -q
"""

import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))

from route_exec.executor import RouteExecutor  # noqa: E402


class FakeReceiver:
    """
    클래스이름: FakeReceiver
    기능: 대기칸 1개 + 경로 리스트 + node_seq를 가진 control_mqtt 흉내
    주요속성: pending, queue, node_seq, accepted, rejected
    주요메서드: push, take_pending, accept, reject, pop_next, remaining, snapshot
    """

    def __init__(self):
        self.pending = None
        self.queue = []
        self.node_seq = 0
        self.accepted = []
        self.rejected = []

    def push(self, start, pairs=(), base=None, plan_id=1, cmd_type="PATH"):
        self.pending = {"cmd_type": cmd_type, "plan_id": plan_id, "start_cmd": start,
                        "pairs": list(pairs), "base_node_seq": self.node_seq if base is None else base}

    def take_pending(self):
        cmd, self.pending = self.pending, None
        return cmd

    def accept(self, cmd):
        self.accepted.append(cmd)
        self.queue = [] if cmd["cmd_type"] == "STOP" else list(cmd["pairs"])

    def reject(self, cmd, reason):
        self.rejected.append((cmd["plan_id"], reason))

    def pop_next(self):
        self.node_seq += 1
        # v0.6 항목 3: 리스트가 비어도 교차로 도착마다 +1
        if not self.queue:
            return None
        return self.queue.pop(0)

    def remaining(self):
        return len(self.queue)

    def snapshot(self):
        return {"node_seq": self.node_seq}


class FakeCar:
    """
    클래스이름: FakeCar
    기능: car_control_mqtt.Car의 상태 이름과 동작 함수를 흉내 (호출 기록)
    주요속성: state, ir, stopped_at_junction, estop_active, calls
    주요메서드: run_junction_command, start_follow, start_reverse, stop_all, set_state
    """

    def __init__(self, state="STOP", ir=2):
        self.state = state
        self.ir = ir
        self.stopped_at_junction = False
        self.estop_active = False
        self.junction_armed = False
        self.rearm_since = 0.0
        self.calls = []

    def set_state(self, s):
        self.state = s

    def run_junction_command(self, cmd):
        self.calls.append(("junction", cmd))
        self.state = {"S": "J_EXIT", "L": "J_TURN", "R": "J_TURN", "B": "R_EXIT"}[cmd]

    def start_follow(self):
        self.calls.append(("follow",))
        self.state = "DRIVE"

    def start_reverse(self):
        self.calls.append(("reverse",))
        self.state = "R_DRIVE"

    def stop_all(self, reason):
        self.calls.append(("stop", reason))
        if self.state != "STOP":
            self.stopped_at_junction = self.state == "J_HOLD"
        self.state = "STOP"


ROUTE1 = [("N2", "R"), ("N6", "L"), ("N7", "S"), ("N8", "R"), ("N12", "P")]


def make(state="STOP", ir=2, **kw):
    rx = FakeReceiver()
    ex = RouteExecutor(rx=rx, b_only_when_stopped=kw.get("b_only", False))
    return rx, FakeCar(state, ir), ex


# ---------------- 판단표 (명세 2장) ----------------

@pytest.mark.parametrize("state,cmd,result,call,final", [
    ("J_HOLD", "S", "EXEC", ("junction", "S"), "J_EXIT"),
    ("J_HOLD", "L", "EXEC", ("junction", "L"), "J_TURN"),
    ("J_HOLD", "B", "EXEC", ("junction", "B"), "R_EXIT"),
    ("STOP", "S", "EXEC", ("follow",), "DRIVE"),
    ("STOP", "B", "EXEC", ("reverse",), "R_DRIVE"),
    ("DRIVE", "S", "CONTINUE", None, "DRIVE"),
    ("STEER", "B", "EXEC", ("reverse",), "R_DRIVE"),
    ("R_DRIVE", "S", "EXEC", ("follow",), "DRIVE"),
    ("R_STEER", "B", "CONTINUE", None, "R_STEER"),
    ("J_APPROACH", "S", "CONTINUE", None, "J_APPROACH"),
])
def test_table_accept(state, cmd, result, call, final):
    rx, car, ex = make(state)
    rx.push(cmd, ROUTE1)
    assert ex.tick(car) == result
    assert car.calls == ([call] if call else [])
    assert car.state == final
    assert len(rx.accepted) == 1 and rx.queue == ROUTE1


@pytest.mark.parametrize("state,cmd,reason", [
    ("STOP", "L", "TURN_OUTSIDE_JUNCTION"),
    ("DRIVE", "R", "TURN_OUTSIDE_JUNCTION"),
    ("R_DRIVE", "L", "TURN_OUTSIDE_JUNCTION"),
    ("J_VERIFY", "L", "TURN_OUTSIDE_JUNCTION"),
    ("J_TURN", "R", "TURN_OUTSIDE_JUNCTION"),
    ("J_APPROACH", "B", "BUSY_JUNCTION_ENTRY"),
])
def test_table_reject_keeps_old_plan(state, cmd, reason):
    rx, car, ex = make(state)
    rx.queue = [("N6", "L")]
    rx.push(cmd, ROUTE1, plan_id=9)
    assert ex.tick(car) == reason
    assert rx.rejected == [(9, reason)] and rx.accepted == []
    assert rx.queue == [("N6", "L")] and car.calls == []
    # 거부해도 차는 멈추지 않고 기존 리스트 유지


def test_turn_at_junction_after_stop():
    rx, car, ex = make("J_HOLD")
    car.stop_all("PLAN_STOP")
    car.calls.clear()
    car.ir = 2
    # 교차로 중심에 멈춰도 센서가 7이 아닐 수 있음 -> 기록으로 판단
    rx.push("R", [("N6", "P")])
    assert ex.tick(car) == "EXEC"
    assert car.calls == [("junction", "R")]


def test_n1_start_on_junction_sensor():
    rx, car, ex = make("STOP", ir=7)
    rx.push("S", ROUTE1)
    assert ex.tick(car) == "EXEC"
    assert car.calls == [("junction", "S")] and car.state == "J_EXIT"
    # 교차로 탈출 함수를 쓰므로 N1을 다시 세지 않음


def test_stop_always_accepted_even_stale():
    rx, car, ex = make("DRIVE")
    rx.queue = list(ROUTE1)
    rx.node_seq = 3
    rx.push("P", cmd_type="STOP", base=0)
    assert ex.tick(car) == "OK"
    assert car.calls == [("stop", "NET_STOP")] and rx.queue == []


def test_path_with_start_p_keeps_new_list():
    rx, car, ex = make("DRIVE")
    rx.push("P", [("N6", "S")])
    assert ex.tick(car) == "OK"
    assert car.state == "STOP" and rx.queue == [("N6", "S")]


def test_stale_base_node_seq_rejected():
    rx, car, ex = make("DRIVE")
    rx.node_seq = 2
    rx.push("S", ROUTE1, base=1, plan_id=5)
    assert ex.tick(car) == "STALE_BASE_NODE_SEQ"
    assert rx.rejected == [(5, "STALE_BASE_NODE_SEQ")]


def test_path_p_stale_stops_and_rejects():
    rx, car, ex = make("DRIVE")
    rx.queue = [("N7", "S")]
    rx.node_seq = 2
    rx.push("P", [("N6", "S")], base=1, plan_id=7)
    assert ex.tick(car) == "STALE_BASE_NODE_SEQ"
    assert car.calls == [("stop", "NET_STOP")] and car.state == "STOP"
    assert rx.rejected == [(7, "STALE_BASE_NODE_SEQ")] and rx.accepted == []
    assert rx.queue == [("N7", "S")]
    # 멈추라는 뜻은 따르되 어긋난 리스트는 받지 않음


def test_path_p_clears_deferred():
    rx, car, ex = make("J_TURN")
    ex.deferred_cmd = "B"
    rx.push("P", [("N6", "S")])
    assert ex.tick(car) == "OK"
    assert ex.deferred_cmd is None and car.state == "STOP"


def test_path_p_stale_when_already_stopped():
    rx, car, ex = make("STOP")
    rx.node_seq = 1
    rx.push("P", [("N6", "S")], base=0, plan_id=8)
    assert ex.tick(car) == "STALE_BASE_NODE_SEQ"
    assert car.calls == [] and rx.rejected == [(8, "STALE_BASE_NODE_SEQ")]


# ---------------- R4 보류 ----------------

def test_deferred_runs_after_turn():
    rx, car, ex = make("J_TURN")
    rx.push("B", ROUTE1)
    assert ex.tick(car) == "DEFERRED"
    ex.tick(car)
    assert car.calls == []
    # 회전 중에는 아직 실행 안 함
    car.state = "DRIVE"
    ex.tick(car)
    assert car.calls == [("reverse",)] and ex.deferred_cmd is None


def test_new_plan_replaces_deferred():
    rx, car, ex = make("J_EXIT")
    rx.push("B", ROUTE1, plan_id=1)
    ex.tick(car)
    rx.push("S", ROUTE1, plan_id=2)
    ex.tick(car)
    assert ex.deferred_cmd == "S"


def test_stop_during_turn_is_immediate():
    rx, car, ex = make("J_TURN")
    rx.push("B", ROUTE1)
    ex.tick(car)
    rx.push("P", cmd_type="STOP")
    assert ex.tick(car) == "OK"
    assert car.state == "STOP" and ex.deferred_cmd is None


# ---------------- 교차로 도착 ----------------

def test_full_route_n1_to_n12():
    rx, car, ex = make("STOP", ir=7)
    rx.push("S", ROUTE1)
    ex.tick(car)
    expect = [("junction", "R"), ("junction", "L"), ("junction", "S"), ("junction", "R"), ("stop", "ARRIVED")]
    car.calls.clear()
    for _ in ROUTE1:
        car.state = "J_HOLD"
        ex.on_junction(car)
    assert car.calls == expect and rx.node_seq == 5


def test_plan_stop_in_middle():
    rx, car, ex = make("J_HOLD")
    rx.queue = [("N2", "P"), ("N3", "S")]
    ex.on_junction(car)
    assert car.calls == [("stop", "PLAN_STOP")]


def test_empty_list_hold():
    rx, car, ex = make("J_HOLD")
    assert ex.on_junction(car) is None
    assert car.calls == [] and car.state == "J_HOLD"
    assert ex.report_state(car) == "STOP"


def test_reverse_recovery_scenario3():
    rx, car, ex = make("STOP", ir=7)
    rx.push("S", ROUTE1)
    ex.tick(car)
    car.state = "J_HOLD"
    ex.on_junction(car)
    # N2 우회전, node_seq 1
    car.state = "DRIVE"
    car.estop_active = True
    # S_N2_N6에서 비상정지
    rx.push("B", [("N2", "L"), ("N3", "R"), ("N7", "L"), ("N8", "R"), ("N12", "P")], base=1, plan_id=3)
    car.calls.clear()
    assert ex.tick(car) == "EXEC" and car.calls == [("reverse",)]
    car.estop_active = False
    car.state = "J_HOLD"
    assert ex.on_junction(car) == ("N2", "L") and rx.node_seq == 2
    # N2를 두 번째로 지나지만 새 계획의 0번


# ---------------- 상태 판정 ----------------

@pytest.mark.parametrize("state,expect", [
    ("DRIVE", "MOVING"), ("STEER", "MOVING"), ("R_DRIVE", "MOVING"), ("R_STEER", "MOVING"),
    ("J_VERIFY", "MOVING"), ("J_APPROACH", "MOVING"), ("J_TURN", "MOVING"), ("J_SETTLE", "MOVING"),
    ("J_EXIT", "MOVING"), ("R_EXIT", "MOVING"), ("J_HOLD", "STOP"), ("STOP", "STOP"),
])
def test_report_state(state, expect):
    rx, car, ex = make(state)
    assert ex.report_state(car) == expect


def test_report_state_estop_overrides():
    rx, car, ex = make("DRIVE")
    car.estop_active = True
    assert ex.report_state(car) == "STOP"


# ---------------- 추가 평가 스위치 ----------------

def test_switch_off_drive_b_reverses():
    rx, car, ex = make("DRIVE", b_only=False)
    rx.push("B", ROUTE1)
    assert ex.tick(car) == "EXEC"


def test_switch_on_drive_b_rejected():
    rx, car, ex = make("DRIVE", b_only=True)
    rx.queue = [("N6", "L")]
    rx.push("B", ROUTE1, plan_id=4)
    assert ex.tick(car) == "NOT_STOPPED"
    assert rx.queue == [("N6", "L")] and car.calls == []


def test_switch_on_estop_b_accepted():
    rx, car, ex = make("DRIVE", b_only=True)
    car.estop_active = True
    rx.push("B", ROUTE1)
    assert ex.tick(car) == "EXEC" and car.calls == [("reverse",)]


def test_switch_on_turning_b_rejected():
    rx, car, ex = make("J_TURN", b_only=True)
    rx.push("B", ROUTE1)
    assert ex.tick(car) == "NOT_STOPPED"
    assert ex.deferred_cmd is None
    # 스위치가 켜지면 회전 중 B는 보류하지 않고 접수 단계에서 거부
