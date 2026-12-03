"""
모듈이름: test_status_reporter
역할: car/control_mqtt/status_reporter.py 의 상태 생성·송신 시점을 MQTT 없이 검증한다 (pytest).
주요구성: state 변환, build_status, 변화 즉시 송신, 주기 송신, 연결 안 됨, 스레드 동작,
          plan_id·last_reject 보고 (항목 5), 빈 리스트 도착 보고 (항목 3)
연동모듈: car/control_mqtt/status_reporter.py, car/control_mqtt/cmd_receiver.py
"""

import json
import os
import re
import sys
import time

import pytest

# ==========================================================
# [상수구역]
# ==========================================================
CAR_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))  # car 폴더
PATH_MSG = json.dumps({"cmd_type": "PATH", "plan_id": 1, "base_node_seq": 0, "start_cmd": "B",
                       "nodes": ["N3", "N7", "N8"], "commands": ["L", "R", "P"]})
# ==========================================================

sys.path.insert(0, CAR_DIR)
from control_mqtt import cmd_receiver as cr  # noqa: E402
from control_mqtt import status_reporter as sr  # noqa: E402


def push(rx, payload):
    """
    함수이름: push
    기능: handle_payload 후 대기 명령을 바로 수락한다 (route_exec 없이 테스트할 때).
    인자: rx (CmdReceiver), payload (str | bytes)
    리턴값: str: handle_payload 결과
    """
    result = rx.handle_payload(payload)
    cmd = rx.take_pending()
    if cmd is not None:
        rx.accept(cmd)
    return result


class FakeSender:
    """
    클래스이름: FakeSender
    기능: MQTT 대신 보낸 payload를 모아 두는 가짜 송신기
    주요속성: sent (list[dict]), ok (bool): False면 연결 안 된 것처럼 실패
    주요메서드: __call__(payload)
    """

    def __init__(self):
        self.sent = []
        self.ok = True

    def __call__(self, payload):
        if not self.ok:
            return False
        self.sent.append(payload)
        return True


@pytest.fixture
def env():
    """
    함수이름: env
    기능: 새 CmdReceiver + FakeSender + StatusReporter 묶음을 준다.
    인자: 없음
    리턴값: tuple(CmdReceiver, FakeSender, StatusReporter)
    """
    rx = cr.CmdReceiver()
    tx = FakeSender()
    rep = sr.StatusReporter(snapshot_func=rx.snapshot, send_func=tx, interval=0.3)
    return rx, tx, rep


@pytest.mark.parametrize("given, expected", [
    ("MOVING", "MOVING"), ("stop", "STOP"), ("HOLD", "STOP"), ("STOP", "STOP"),
    ("FOLLOW", "MOVING"), ("TURN", "MOVING"), ("EXIT", "MOVING"), ("approach", "MOVING"),
])
def test_to_report_state(given, expected):
    assert sr.to_report_state(given) == expected


@pytest.mark.parametrize("given, expected", [
    ("J_HOLD", "STOP"), ("DRIVE", "MOVING"), ("STEER", "MOVING"), ("J_TURN", "MOVING"),
    ("J_EXIT", "MOVING"), ("R_DRIVE", "MOVING"), ("R_STEER", "MOVING"), ("R_EXIT", "MOVING"),
])
def test_to_report_state_car_1(given, expected):
    assert sr.to_report_state(given) == expected


@pytest.mark.parametrize("car_file", ["car.py", "car_1.py"])
def test_every_car_state_is_mapped(car_file):
    """car.py / car_1.py 에 있는 상태 이름이 모두 CAR_STATE_MAP에 있는지 (빠지면 보고가 멈춤)."""
    path = os.path.join(CAR_DIR, car_file)
    if not os.path.exists(path):
        pytest.skip("%s 없음" % car_file)
    src = open(path, encoding="utf-8").read()
    names = set(re.findall(r'self\.state\s*=\s*"([A-Z_]+)"', src))
    names |= set(re.findall(r'^ST_\w+\s*=\s*"([A-Z_]+)"', src, flags=re.M))
    assert names, "상태 이름을 못 찾음"
    missing = sorted(n for n in names if n not in sr.CAR_STATE_MAP)
    assert missing == [], "CAR_STATE_MAP에 없음: %s" % missing


@pytest.mark.parametrize("bad", ["FLY", "", None, 3])
def test_to_report_state_rejects_unknown(bad):
    with pytest.raises(ValueError):
        sr.to_report_state(bad)


def test_build_status_format():
    s = sr.build_status({"current_node": "N3", "node_seq": 1, "plan_id": 7,
                         "last_reject": {"plan_id": 8, "reason": "STALE_BASE_NODE_SEQ"}},
                        "MOVING", now=100.0)
    assert s == {"state": "MOVING", "passed_node": "N3", "node_seq": 1, "plan_id": 7,
                 "last_reject": {"plan_id": 8, "reason": "STALE_BASE_NODE_SEQ"},
                 "timestamp": 100.0}
    assert json.loads(json.dumps(s)) == s
    s0 = sr.build_status(cr.CmdReceiver().snapshot(), "STOP", now=1.0)
    assert s0["passed_node"] is None and s0["node_seq"] == 0
    assert s0["plan_id"] is None and s0["last_reject"] is None


def test_sends_N3_then_N7_immediately_on_junction(env):
    rx, tx, rep = env
    push(rx, PATH_MSG)
    rep.set_state("MOVING")
    assert rep.tick(now=0.0)["passed_node"] is None   # 첫 보고
    rx.pop_next()                                       # N3 교차로 도착
    assert rep.tick(now=0.01) is not None               # 주기 안 됐어도 즉시
    rx.pop_next()                                       # N7 교차로 도착
    assert rep.tick(now=0.02) is not None
    nodes = [(p["passed_node"], p["node_seq"]) for p in tx.sent]
    assert nodes == [(None, 0), ("N3", 1), ("N7", 2)]


def test_missed_nodes_filled_from_history(env):
    rx, tx, rep = env
    push(rx, PATH_MSG)
    rep.tick(now=0.0)
    rx.pop_next()          # N3
    rx.pop_next()          # N7  (tick 사이에 두 교차로)
    rx.pop_next()          # N8
    rep.tick(now=0.01)
    nodes = [(p["passed_node"], p["node_seq"]) for p in tx.sent]
    assert nodes == [(None, 0), ("N3", 1), ("N7", 2), ("N8", 3)]


def test_periodic_and_no_spam(env):
    rx, tx, rep = env
    assert rep.tick(now=0.0) is not None
    assert rep.tick(now=0.1) is None      # 변화 없음 + 주기 전
    assert rep.tick(now=0.29) is None
    assert rep.tick(now=0.31) is not None  # 주기 도달
    assert len(tx.sent) == 2


def test_state_change_sent_immediately(env):
    rx, tx, rep = env
    rep.tick(now=0.0)
    rep.set_state("FOLLOW")                 # car.py 상태 이름 -> MOVING
    assert rep.tick(now=0.05)["state"] == "MOVING"
    rep.set_state("HOLD")
    assert rep.tick(now=0.06)["state"] == "STOP"


def test_state_getter_used(env):
    rx, tx, _ = env
    car_state = {"v": "TURN"}
    rep = sr.StatusReporter(snapshot_func=rx.snapshot, send_func=tx,
                            state_getter=lambda: car_state["v"])
    assert rep.tick(now=0.0)["state"] == "MOVING"
    car_state["v"] = "WEIRD"                # 이상한 값 -> 마지막 값 유지
    assert rep.tick(now=1.0)["state"] == "MOVING"
    car_state["v"] = "STOP"
    assert rep.tick(now=1.01)["state"] == "STOP"


def test_not_connected_retries_without_losing_node(env):
    rx, tx, rep = env
    push(rx, PATH_MSG)
    rep.tick(now=0.0)
    tx.ok = False                            # 연결 끊김
    rx.pop_next()
    assert rep.tick(now=0.01) is None
    tx.ok = True                             # 재연결
    assert rep.tick(now=0.02)["passed_node"] == "N3"


def test_stop_command_keeps_passed_node(env):
    rx, tx, rep = env
    push(rx, PATH_MSG)
    rx.pop_next()
    push(rx, json.dumps({"cmd_type": "STOP", "plan_id": 2}))
    rep.set_state("STOP")
    p = rep.tick(now=0.0)
    assert p["passed_node"] == "N3" and p["state"] == "STOP"


def test_thread_runs_and_stops(env):
    rx, tx, rep = env
    push(rx, PATH_MSG)
    rep.start()            # send_func가 가짜라 MQTT 연결은 안 함
    try:
        time.sleep(0.1)
        rx.pop_next()
        time.sleep(0.1)
        rx.pop_next()
        time.sleep(0.1)
    finally:
        rep.stop()
    seqs = [p["node_seq"] for p in tx.sent]
    assert 1 in seqs and 2 in seqs
    n = len(tx.sent)
    time.sleep(0.4)
    assert len(tx.sent) == n                 # stop 후에는 안 보냄
    assert rep.last_sent()["passed_node"] == "N7"


def test_plan_id_reported_after_accept(env):
    rx, tx, rep = env
    rx.handle_payload(PATH_MSG)
    assert rep.tick(now=0.0)["plan_id"] is None        # 대기칸에만 있음 -> 아직 실행 중 아님
    rx.accept(rx.take_pending())
    p = rep.tick(now=0.01)                              # 주기 전이라도 수락되면 즉시
    assert p is not None and p["plan_id"] == 1


def test_reject_reported_immediately(env):
    rx, tx, rep = env
    push(rx, PATH_MSG)
    rep.tick(now=0.0)
    rx.handle_payload(json.dumps({"cmd_type": "PATH", "plan_id": 2, "base_node_seq": 5,
                                  "start_cmd": "L", "nodes": ["N9"], "commands": ["P"]}))
    rx.reject(rx.take_pending(), "STALE_BASE_NODE_SEQ")
    p = rep.tick(now=0.01)                              # 주기 전이라도 거부되면 즉시
    assert p is not None
    assert p["plan_id"] == 1                            # 실행 중 계획은 그대로
    assert p["last_reject"] == {"plan_id": 2, "reason": "STALE_BASE_NODE_SEQ"}
    assert rep.tick(now=0.02) is None                   # 같은 거부로 또 보내지 않음


def test_missed_nodes_carry_plan_id(env):
    rx, tx, rep = env
    push(rx, PATH_MSG)
    rep.tick(now=0.0)
    rx.pop_next()          # N3
    rx.pop_next()          # N7
    rx.pop_next()          # N8
    rep.tick(now=0.01)
    assert [p["plan_id"] for p in tx.sent[1:]] == [1, 1, 1]


def test_publish_now_then_tick_no_resend(env):
    # 즉시 보고·보충·publish_now가 같은 키 모양을 써서, 내용이 같으면 다시 보내지 않는다
    rx, tx, rep = env
    push(rx, PATH_MSG)
    rep._last_sent_time = 0.0
    assert rep.publish_now()
    n = len(tx.sent)
    rep._last_sent_time = 0.0
    assert rep.tick(now=0.01) is None
    assert len(tx.sent) == n


def test_empty_list_arrival_reported_as_null(env):
    rx, tx, rep = env
    push(rx, json.dumps({"cmd_type": "PATH", "plan_id": 1, "base_node_seq": 0,
                         "start_cmd": "S", "nodes": ["N3"], "commands": ["P"]}))
    rep.tick(now=0.0)
    rx.pop_next()          # N3
    rx.pop_next()          # 리스트가 빈 채로 다음 교차로 도착
    rep.tick(now=0.01)
    nodes = [(p["passed_node"], p["node_seq"]) for p in tx.sent]
    assert nodes == [(None, 0), ("N3", 1), (None, 2)]


def test_status_key_ignores_timestamp():
    a = sr.build_status({"current_node": "N3", "node_seq": 1, "plan_id": 1,
                         "last_reject": {"reason": "X", "plan_id": 2}}, "MOVING", now=1.0)
    b = sr.build_status({"current_node": "N3", "node_seq": 1, "plan_id": 1,
                         "last_reject": {"plan_id": 2, "reason": "X"}}, "MOVING", now=2.0)
    assert sr.status_key(a) == sr.status_key(b)
    assert sr.status_key(a)[2] == 1          # node_seq는 3번째 칸 (빠진 노드 보충이 [2]로 읽음)
