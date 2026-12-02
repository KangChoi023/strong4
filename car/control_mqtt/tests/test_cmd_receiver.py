"""
모듈이름: test_cmd_receiver
역할: car/control_mqtt/cmd_receiver.py 의 수신·파싱·빼기 동작을 MQTT 없이 검증한다 (pytest).
주요구성: 정상 경로, 리스트 끝, 링버퍼, 중복 plan_id, 교체, STOP, 형식 오류, 동시성 테스트
연동모듈: car/control_mqtt/cmd_receiver.py
"""

import json
import os
import sys
import threading

import pytest

# ==========================================================
# [상수구역]
# ==========================================================
CAR_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))  # car 폴더
SAMPLE = {"cmd_type": "PATH", "plan_id": 1, "start_cmd": "S",
          "nodes": ["N2", "N6", "N7", "N8", "N12"],
          "commands": ["R", "L", "S", "R", "P"]}
# ==========================================================

sys.path.insert(0, CAR_DIR)
from control_mqtt import cmd_receiver as cr  # noqa: E402


def msg(**overrides):
    """
    함수이름: msg
    기능: SAMPLE을 바탕으로 일부 필드를 바꾼 JSON 문자열을 만든다 (값이 None이면 필드 삭제).
    인자: overrides: 바꿀 필드
    리턴값: str
    """
    d = dict(SAMPLE)
    for k, v in overrides.items():
        if v is None:
            d.pop(k, None)
        else:
            d[k] = v
    return json.dumps(d)


@pytest.fixture
def rx():
    """
    함수이름: rx
    기능: 테스트마다 새 CmdReceiver 인스턴스를 준다.
    인자: 없음
    리턴값: cr.CmdReceiver
    """
    return cr.CmdReceiver()


def test_normal_path_pops_in_order(rx):
    assert rx.handle_payload(msg().encode()) == cr.RESULT_PATH
    assert rx.take_start_cmd() == "S"
    assert rx.take_start_cmd() is None  # 한 번만
    assert rx.remaining() == 5
    expected = list(zip(SAMPLE["nodes"], SAMPLE["commands"]))
    for i, pair in enumerate(expected):
        assert rx.pop_next() == pair
        snap = rx.snapshot()
        assert snap["current"] == pair
        assert snap["remaining"] == 4 - i


def test_none_at_end_of_list(rx):
    assert rx.pop_next() is None  # 아무것도 안 받았을 때
    rx.handle_payload(msg(nodes=["N1"], commands=["P"]))
    assert rx.pop_next() == ("N1", "P")
    assert rx.pop_next() is None
    assert rx.pop_next() is None
    assert rx.snapshot()["current"] == ("N1", "P")  # 현재 행동은 유지


def test_current_node_and_node_seq(rx):
    snap = rx.snapshot()
    assert snap["current_node"] is None and snap["node_seq"] == 0
    rx.handle_payload(msg())
    rx.pop_next()
    rx.pop_next()
    snap = rx.snapshot()
    assert snap["current_node"] == "N6" and snap["node_seq"] == 2
    # 새 PATH가 와도 위치와 node_seq는 이어진다 (리셋 안 함)
    rx.handle_payload(msg(plan_id=2, nodes=["N7"], commands=["P"]))
    assert rx.snapshot()["current_node"] == "N6"
    rx.pop_next()
    rx.pop_next()  # 빈 리스트 -> 증가 안 함
    snap = rx.snapshot()
    assert snap["current_node"] == "N7" and snap["node_seq"] == 3


def test_history_ring_buffer_max_5(rx):
    nodes = ["N%d" % i for i in range(8)]
    rx.handle_payload(msg(nodes=nodes, commands=["S"] * 8))
    for _ in range(8):
        rx.pop_next()
    hist = rx.snapshot()["history"]
    assert len(hist) == 5
    assert [n for n, _ in hist] == nodes[-5:]


def test_duplicate_plan_id_ignored(rx):
    assert rx.handle_payload(msg()) == cr.RESULT_PATH
    rx.take_start_cmd()
    rx.pop_next()
    rx.pop_next()
    # QoS 1 재전달: 같은 plan_id -> 무시 (진행 상태 유지, start_cmd 다시 안 나옴)
    assert rx.handle_payload(msg()) == cr.RESULT_DUPLICATE
    assert rx.remaining() == 3
    assert rx.take_start_cmd() is None
    assert rx.snapshot()["dup_count"] == 1


def test_no_plan_id_is_never_duplicate(rx):
    assert rx.handle_payload(msg(plan_id=None)) == cr.RESULT_PATH
    rx.pop_next()
    assert rx.handle_payload(msg(plan_id=None)) == cr.RESULT_PATH
    assert rx.remaining() == 5


def test_missing_cmd_type_means_path(rx):
    assert rx.handle_payload(msg(cmd_type=None)) == cr.RESULT_PATH
    assert rx.remaining() == 5


def test_new_path_replaces_list(rx):
    rx.handle_payload(msg())
    rx.take_start_cmd()
    rx.pop_next()
    assert rx.handle_payload(msg(plan_id=2, start_cmd="B", nodes=["N2", "N3"],
                                 commands=["L", "P"])) == cr.RESULT_PATH
    assert rx.take_start_cmd() == "B"
    assert rx.snapshot()["queue"] == [("N2", "L"), ("N3", "P")]
    assert rx.snapshot()["plan_id"] == 2
    assert rx.pop_next() == ("N2", "L")
    assert rx.pop_next() == ("N3", "P")
    assert rx.pop_next() is None


def test_stop(rx):
    rx.handle_payload(msg())
    rx.take_start_cmd()
    rx.pop_next()
    stop = json.dumps({"cmd_type": "STOP", "start_cmd": "P", "nodes": [], "commands": []})
    assert rx.handle_payload(stop) == cr.RESULT_STOP
    assert rx.remaining() == 0
    assert rx.pop_next() is None
    assert rx.take_start_cmd() == "P"
    assert rx.take_start_cmd() is None
    snap = rx.snapshot()
    assert snap["cmd_type"] == "STOP"
    # 차는 마지막 도착 노드에 서 있으므로 위치(current)는 유지
    assert snap["current"] == ("N2", "R") and snap["current_node"] == "N2"
    # STOP 자체는 start_cmd/nodes가 이상해도 P로 처리
    assert rx.handle_payload(json.dumps({"cmd_type": "STOP"})) == cr.RESULT_STOP
    assert rx.take_start_cmd() == "P"
    # STOP 뒤에는 같은 plan_id의 PATH도 새 명령으로 받는다
    assert rx.handle_payload(msg()) == cr.RESULT_PATH
    assert rx.remaining() == 5


@pytest.mark.parametrize("payload", [
    b"this is not json",                               # 1. JSON 아님
    b'["N2", "R"]',                                    # 2. 객체 아님
    msg(start_cmd="X").encode(),                       # 3. start_cmd 이상
    msg(nodes=["N2", "N6"]).encode(),                  # 4. 길이 다름
    msg(commands=["R", "L", "S", "R", "Q"]).encode(),  # 5. 행동 이상
    msg(plan_id="1").encode(),                         # 6. plan_id 정수 아님
], ids=["not_json", "not_object", "bad_start_cmd", "len_mismatch",
        "bad_action", "plan_id_not_int"])
def test_format_errors_not_applied(rx, payload):
    rx.handle_payload(msg(plan_id=7))
    rx.take_start_cmd()
    rx.pop_next()
    before = rx.snapshot()

    assert rx.handle_payload(payload) == cr.RESULT_ERROR

    after = rx.snapshot()
    for key in ("queue", "plan_id", "start_cmd", "current", "history"):
        assert after[key] == before[key], key
    assert rx.take_start_cmd() is None
    assert after["error_count"] == before["error_count"] + 1
    assert after["last_error"]


@pytest.mark.parametrize("payload", [
    msg(plan_id=1.5), msg(plan_id=True), msg(cmd_type="GO"),
    msg(start_cmd=None), msg(nodes="N2"), msg(nodes=["N2", 3, "N7", "N8", "N12"]),
    b"\xff\xfe", "", "null",
])
def test_more_format_errors(rx, payload):
    assert rx.handle_payload(payload) == cr.RESULT_ERROR
    assert rx.remaining() == 0


def test_module_level_api():
    cr.handle_payload(json.dumps({"cmd_type": "STOP"}))  # 초기화
    cr.take_start_cmd()
    assert cr.handle_payload(msg(plan_id=12345)) == cr.RESULT_PATH
    assert cr.take_start_cmd() == "S"
    assert cr.pop_next() == ("N2", "R")
    assert cr.remaining() == 4
    assert cr.snapshot()["current"] == ("N2", "R")
    cr.handle_payload(json.dumps({"cmd_type": "STOP"}))


def test_concurrent_push_and_pop(rx):
    """MQTT 콜백 스레드(넣기)와 메인 루프(빼기)가 동시에 돌아도 상태가 깨지지 않는다."""
    n_plans = 2000
    plan_len = 6
    popped = []
    errors = []
    done = threading.Event()

    def producer():
        try:
            for pid in range(1, n_plans + 1):
                nodes = ["P%d_%d" % (pid, i) for i in range(plan_len)]
                rx.handle_payload(msg(plan_id=pid, nodes=nodes, commands=["S"] * plan_len))
                if pid % 3 == 0:
                    rx.handle_payload(msg(plan_id=pid, nodes=nodes, commands=["S"] * plan_len))
        except Exception as e:  # pragma: no cover
            errors.append(e)
        finally:
            done.set()

    def consumer():
        try:
            while not done.is_set() or rx.remaining():
                item = rx.pop_next()
                if item is not None:
                    popped.append(item)
                rx.take_start_cmd()
                rx.snapshot()
        except Exception as e:  # pragma: no cover
            errors.append(e)

    threads = [threading.Thread(target=producer), threading.Thread(target=consumer)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=30)
    assert not any(t.is_alive() for t in threads)
    assert errors == []

    snap = rx.snapshot()
    assert snap["remaining"] == 0
    assert snap["plan_id"] == n_plans
    assert snap["dup_count"] == n_plans // 3
    assert len(snap["history"]) <= cr.HISTORY_SIZE
    assert snap["history"] == popped[-len(snap["history"]):]

    # 한 plan 안에서는 항상 앞에서부터 순서대로, 중복 없이 빠져야 한다
    last_idx = {}
    for node, action in popped:
        assert action == "S"
        pid, idx = (int(x) for x in node[1:].split("_"))
        assert idx > last_idx.get(pid, -1)
        last_idx[pid] = idx
    # plan 번호는 줄어들지 않는다 (옛 plan으로 되돌아가지 않음)
    pids = [int(n[1:].split("_")[0]) for n, _ in popped]
    assert pids == sorted(pids)
