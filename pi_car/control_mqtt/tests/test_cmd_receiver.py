"""
모듈이름: test_cmd_receiver
역할: car/control_mqtt/cmd_receiver.py 의 수신·검증·대기칸·수락/거부·빼기 동작을 MQTT 없이 검증한다 (pytest).
주요구성: 정상 경로, 대기칸, 수락/거부, 리스트 끝, 링버퍼, plan_id 최대값 거르기, 교체, STOP,
          형식 오류, 모듈 API, 동시성 테스트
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
SAMPLE = {"cmd_type": "PATH", "plan_id": 1, "base_node_seq": 0, "start_cmd": "S",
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


def stop_msg(plan_id=None):
    """
    함수이름: stop_msg
    기능: STOP 메시지 JSON 문자열을 만든다.
    인자: plan_id (int | None): None이면 plan_id 필드 없이
    리턴값: str
    """
    d = {"cmd_type": "STOP"}
    if plan_id is not None:
        d["plan_id"] = plan_id
    return json.dumps(d)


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


@pytest.fixture
def rx():
    """
    함수이름: rx
    기능: 테스트마다 새 CmdReceiver 인스턴스를 준다.
    인자: 없음
    리턴값: cr.CmdReceiver
    """
    return cr.CmdReceiver()


# ----------------------------------------------------------
# 정상 경로 / 대기칸 / 수락·거부 (항목 4·5)
# ----------------------------------------------------------
def test_normal_path_pops_in_order(rx):
    assert rx.handle_payload(msg().encode()) == cr.RESULT_PATH
    cmd = rx.take_pending()
    assert cmd["start_cmd"] == "S" and cmd["base_node_seq"] == 0 and cmd["plan_id"] == 1
    assert rx.take_pending() is None  # 한 번만
    rx.accept(cmd)
    assert rx.remaining() == 5
    expected = list(zip(SAMPLE["nodes"], SAMPLE["commands"]))
    for i, pair in enumerate(expected):
        assert rx.pop_next() == pair
        snap = rx.snapshot()
        assert snap["current"] == pair
        assert snap["remaining"] == 4 - i


def test_path_not_applied_until_accept(rx):
    push(rx, msg())
    rx.pop_next()
    before = rx.snapshot()
    assert rx.handle_payload(msg(plan_id=2, nodes=["N9"], commands=["P"])) == cr.RESULT_PATH
    snap = rx.snapshot()
    # 받기만 해서는 리스트·실행 중 계획이 그대로
    assert snap["queue"] == before["queue"]
    assert snap["plan_id"] == 1
    assert snap["pending"]["plan_id"] == 2
    rx.accept(rx.take_pending())
    snap = rx.snapshot()
    assert snap["queue"] == [("N9", "P")] and snap["plan_id"] == 2
    assert snap["pending"] is None


def test_pending_keeps_latest_only(rx):
    rx.handle_payload(msg(plan_id=1))
    rx.handle_payload(msg(plan_id=2, nodes=["N3"], commands=["P"]))
    cmd = rx.take_pending()
    assert cmd["plan_id"] == 2
    assert rx.take_pending() is None


def test_reject_keeps_list_and_records(rx):
    push(rx, msg())
    rx.pop_next()
    rx.handle_payload(msg(plan_id=2, base_node_seq=0, nodes=["N9"], commands=["P"]))
    cmd = rx.take_pending()
    rx.reject(cmd, "STALE_BASE_NODE_SEQ")
    snap = rx.snapshot()
    assert snap["queue"] == list(zip(SAMPLE["nodes"], SAMPLE["commands"]))[1:]
    assert snap["plan_id"] == 1
    assert snap["last_reject"] == {"plan_id": 2, "reason": "STALE_BASE_NODE_SEQ"}
    # snapshot은 복사본이라 바꿔도 내부 값은 그대로
    snap["last_reject"]["reason"] = "X"
    assert rx.snapshot()["last_reject"]["reason"] == "STALE_BASE_NODE_SEQ"


def test_rejected_plan_resend_dropped(rx):
    push(rx, msg(plan_id=104))
    rx.handle_payload(msg(plan_id=105))
    rx.reject(rx.take_pending(), "TURN_OUTSIDE_JUNCTION")
    # 거부된 105가 재전송돼도 다시 판단하지 않는다 (최대값은 내리지 않음)
    assert rx.handle_payload(msg(plan_id=105)) == cr.RESULT_DUPLICATE
    assert rx.take_pending() is None
    assert rx.snapshot()["plan_id"] == 104


def test_resend_while_deciding_dropped(rx):
    # route_exec가 꺼내서 판단하는 사이에 같은 계획이 다시 와도 대기칸에 다시 들어가지 않는다
    rx.handle_payload(msg(plan_id=6))
    cmd = rx.take_pending()
    assert rx.handle_payload(msg(plan_id=6)) == cr.RESULT_DUPLICATE
    rx.accept(cmd)
    assert rx.take_pending() is None


# ----------------------------------------------------------
# 리스트 끝 / node_seq (항목 3)
# ----------------------------------------------------------
def test_none_at_end_of_list(rx):
    assert rx.pop_next() is None  # 아무것도 안 받았을 때도 교차로 도착
    snap = rx.snapshot()
    assert snap["node_seq"] == 1 and snap["current_node"] is None
    push(rx, msg(nodes=["N1"], commands=["P"]))
    assert rx.pop_next() == ("N1", "P")
    assert rx.pop_next() is None
    snap = rx.snapshot()
    assert snap["node_seq"] == 3
    assert snap["current"] == (None, None) and snap["current_node"] is None
    assert snap["history"][-1] == (None, None)


def test_current_node_and_node_seq(rx):
    snap = rx.snapshot()
    assert snap["current_node"] is None and snap["node_seq"] == 0
    push(rx, msg())
    rx.pop_next()
    rx.pop_next()
    snap = rx.snapshot()
    assert snap["current_node"] == "N6" and snap["node_seq"] == 2
    # 새 PATH를 수락해도 위치와 node_seq는 이어진다 (리셋 안 함)
    push(rx, msg(plan_id=2, base_node_seq=2, nodes=["N7"], commands=["P"]))
    assert rx.snapshot()["current_node"] == "N6"
    rx.pop_next()
    snap = rx.snapshot()
    assert snap["current_node"] == "N7" and snap["node_seq"] == 3
    rx.pop_next()  # 빈 리스트 -> 그래도 +1, 이름은 모름
    snap = rx.snapshot()
    assert snap["current_node"] is None and snap["node_seq"] == 4


def test_history_ring_buffer_max_5(rx):
    nodes = ["N%d" % i for i in range(8)]
    push(rx, msg(nodes=nodes, commands=["S"] * 8))
    for _ in range(8):
        rx.pop_next()
    hist = rx.snapshot()["history"]
    assert len(hist) == 5
    assert [n for n, _ in hist] == nodes[-5:]


# ----------------------------------------------------------
# plan_id 거르기 (항목 1·9 + STOP 보완)
# ----------------------------------------------------------
def test_duplicate_plan_id_ignored(rx):
    assert push(rx, msg()) == cr.RESULT_PATH
    rx.pop_next()
    rx.pop_next()
    # QoS 1 재전달: 같은 plan_id -> 버림 (진행 상태 유지, 대기칸에도 안 들어감)
    assert rx.handle_payload(msg()) == cr.RESULT_DUPLICATE
    assert rx.remaining() == 3
    assert rx.take_pending() is None
    assert rx.snapshot()["dup_count"] == 1


def test_smaller_plan_id_dropped(rx):
    # A(104) -> B(105) -> A 재전송: 옛 계획으로 되돌아가지 않는다
    push(rx, msg(plan_id=104))
    push(rx, msg(plan_id=105, nodes=["N3"], commands=["P"]))
    assert rx.handle_payload(msg(plan_id=104)) == cr.RESULT_DUPLICATE
    assert rx.take_pending() is None
    snap = rx.snapshot()
    assert snap["plan_id"] == 105 and snap["max_plan_id"] == 105


def test_path_without_plan_id_is_error(rx):
    assert rx.handle_payload(msg(plan_id=None)) == cr.RESULT_ERROR
    assert rx.take_pending() is None


def test_missing_cmd_type_means_path(rx):
    assert push(rx, msg(cmd_type=None)) == cr.RESULT_PATH
    assert rx.remaining() == 5


def test_new_path_replaces_list(rx):
    push(rx, msg())
    rx.pop_next()
    assert rx.handle_payload(msg(plan_id=2, base_node_seq=1, start_cmd="B",
                                 nodes=["N2", "N3"], commands=["L", "P"])) == cr.RESULT_PATH
    cmd = rx.take_pending()
    assert cmd["start_cmd"] == "B" and cmd["base_node_seq"] == 1
    rx.accept(cmd)
    assert rx.snapshot()["queue"] == [("N2", "L"), ("N3", "P")]
    assert rx.snapshot()["plan_id"] == 2
    assert rx.pop_next() == ("N2", "L")
    assert rx.pop_next() == ("N3", "P")
    assert rx.pop_next() is None


def test_stop(rx):
    push(rx, msg(plan_id=5))
    rx.pop_next()
    stop = json.dumps({"cmd_type": "STOP", "plan_id": 6, "start_cmd": "P",
                       "nodes": [], "commands": []})
    assert rx.handle_payload(stop) == cr.RESULT_STOP
    # STOP도 대기칸을 거친다: 수락 전에는 리스트 그대로
    assert rx.remaining() == 4
    cmd = rx.take_pending()
    assert cmd["cmd_type"] == "STOP" and cmd["start_cmd"] == "P" and cmd["plan_id"] == 6
    rx.accept(cmd)
    assert rx.remaining() == 0
    snap = rx.snapshot()
    assert snap["cmd_type"] == "STOP"
    assert snap["plan_id"] is None          # 실행 중인 계획 없음
    assert snap["max_plan_id"] == 6         # 최대값은 유지
    # 차는 마지막 도착 노드에 서 있으므로 위치(current)는 유지
    assert snap["current"] == ("N2", "R") and snap["current_node"] == "N2"
    # STOP 자체는 start_cmd/nodes가 이상해도 P로 처리
    assert rx.handle_payload(stop_msg()) == cr.RESULT_STOP
    assert rx.take_pending()["start_cmd"] == "P"
    # STOP 뒤 옛 계획(5) 재전송은 버린다 (항목 9)
    assert rx.handle_payload(msg(plan_id=5)) == cr.RESULT_DUPLICATE
    assert rx.take_pending() is None


def test_stop_with_plan_id_resend_dropped(rx):
    # STOP(106) -> PATH(107) 수락 -> STOP(106) 재전송: 107 경로를 지운다면 안 됨
    push(rx, stop_msg(106))
    push(rx, msg(plan_id=107))
    assert rx.handle_payload(stop_msg(106)) == cr.RESULT_DUPLICATE
    assert rx.take_pending() is None
    snap = rx.snapshot()
    assert snap["plan_id"] == 107 and snap["remaining"] == 5


def test_stop_without_plan_id_always_queued(rx):
    push(rx, msg(plan_id=10))
    assert rx.handle_payload(stop_msg()) == cr.RESULT_STOP
    assert rx.handle_payload(stop_msg()) == cr.RESULT_STOP
    assert rx.snapshot()["max_plan_id"] == 10   # 번호 없는 STOP은 최대값을 안 바꿈


def test_stop_overwritten_by_newer_path(rx):
    # 대기 중인 STOP을 더 새 PATH가 덮으면 관제의 최신 의도(PATH)를 따른다
    rx.handle_payload(stop_msg(20))
    rx.handle_payload(msg(plan_id=21))
    assert rx.take_pending()["plan_id"] == 21


# ----------------------------------------------------------
# 형식 오류
# ----------------------------------------------------------
@pytest.mark.parametrize("payload", [
    b"this is not json",                               # 1. JSON 아님
    b'["N2", "R"]',                                    # 2. 객체 아님
    msg(start_cmd="X").encode(),                       # 3. start_cmd 이상
    msg(nodes=["N2", "N6"]).encode(),                  # 4. 길이 다름
    msg(commands=["R", "L", "S", "R", "Q"]).encode(),  # 5. 행동 이상
    msg(plan_id="1").encode(),                         # 6. plan_id 정수 아님
    msg(plan_id=None).encode(),                        # 7. PATH에 plan_id 없음
    msg(base_node_seq=None).encode(),                  # 8. base_node_seq 없음
    msg(base_node_seq=-1).encode(),                    # 9. base_node_seq 음수
    msg(base_node_seq=True).encode(),                  # 10. base_node_seq bool
], ids=["not_json", "not_object", "bad_start_cmd", "len_mismatch", "bad_action",
        "plan_id_not_int", "no_plan_id", "no_base_node_seq", "negative_base_node_seq",
        "bool_base_node_seq"])
def test_format_errors_not_applied(rx, payload):
    push(rx, msg(plan_id=7))
    rx.pop_next()
    before = rx.snapshot()

    assert rx.handle_payload(payload) == cr.RESULT_ERROR

    after = rx.snapshot()
    for key in ("queue", "plan_id", "max_plan_id", "pending", "current", "history"):
        assert after[key] == before[key], key
    assert rx.take_pending() is None
    assert after["error_count"] == before["error_count"] + 1
    assert after["last_error"]


@pytest.mark.parametrize("payload", [
    msg(plan_id=1.5), msg(plan_id=True), msg(cmd_type="GO"),
    msg(start_cmd=None), msg(nodes="N2"), msg(nodes=["N2", 3, "N7", "N8", "N12"]),
    msg(base_node_seq=1.0), msg(base_node_seq="0"),
    b"\xff\xfe", "", "null",
])
def test_more_format_errors(rx, payload):
    assert rx.handle_payload(payload) == cr.RESULT_ERROR
    assert rx.take_pending() is None
    assert rx.remaining() == 0


# ----------------------------------------------------------
# 모듈 API / 동시성
# ----------------------------------------------------------
def test_module_level_api():
    assert not hasattr(cr, "take_start_cmd")
    # 기본 인스턴스는 다른 테스트와 공유되므로 아주 큰 번호를 쓴다
    base = cr.snapshot()["max_plan_id"] + 1000
    assert cr.handle_payload(msg(plan_id=base)) == cr.RESULT_PATH
    cmd = cr.take_pending()
    assert cmd["start_cmd"] == "S"
    cr.accept(cmd)
    assert cr.pop_next() == ("N2", "R")
    assert cr.remaining() == 4
    assert cr.snapshot()["current"] == ("N2", "R")
    cr.handle_payload(msg(plan_id=base + 1))
    cr.reject(cr.take_pending(), "TURN_OUTSIDE_JUNCTION")
    assert cr.snapshot()["last_reject"] == {"plan_id": base + 1, "reason": "TURN_OUTSIDE_JUNCTION"}
    cr.handle_payload(stop_msg(base + 2))
    cr.accept(cr.take_pending())
    assert cr.remaining() == 0


def test_concurrent_push_and_pop(rx):
    """MQTT 콜백 스레드(넣기)와 메인 루프(꺼내기·수락·빼기)가 동시에 돌아도 상태가 깨지지 않는다."""
    n_plans = 2000
    plan_len = 6
    popped = []
    accepted = []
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
            while True:
                finished = done.is_set()
                cmd = rx.take_pending()
                if cmd is not None:
                    rx.accept(cmd)
                    accepted.append(cmd["plan_id"])
                item = rx.pop_next()
                if item is not None:
                    popped.append(item)
                rx.snapshot()
                if finished and cmd is None and not rx.remaining():
                    break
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
    assert snap["pending"] is None
    assert snap["plan_id"] == n_plans == snap["max_plan_id"]
    assert snap["dup_count"] == n_plans // 3
    # 수락된 계획 번호는 항상 커지기만 한다 (같은 계획을 두 번 수락하지 않음)
    assert accepted == sorted(set(accepted))
    assert len(snap["history"]) <= cr.HISTORY_SIZE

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
