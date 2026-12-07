"""
모듈이름: test_v07_protocol.py
역할: MQTT 규약 v0.7 관제 측 반영 사항(plan_id 발급, base_node_seq, STOP 번호 생략, 적용 확인,
      STALE 거부 시 위치 되돌리기·재계산, 유실 재전송, BUSY_JUNCTION_ENTRY 대기, 연속 3회 실패 STOP)을 검증합니다.
주요구성:
    - TestV07PlanPayload (테스트클래스): plan_id / base_node_seq / STOP 페이로드 형식 및 링버퍼·타임아웃 기본값 검증
    - TestV07PlanConfirmation (테스트클래스): 적용·거부·유실·BUSY·연속 실패 처리 시나리오 검증
연동모듈:
    - control_logic.orchestrator, control_logic.plan_tracker, control_logic.mqtt_client (InMemoryMQTTClient)
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
import unittest

_PKG_ROOT = Path(__file__).resolve().parent.parent
if str(_PKG_ROOT.parent) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT.parent))
if "control_logic" not in sys.modules:
    _spec = importlib.util.spec_from_file_location(
        "control_logic",
        _PKG_ROOT / "__init__.py",
        submodule_search_locations=[str(_PKG_ROOT)],
    )
    if _spec is not None and _spec.loader is not None:
        _mod = importlib.util.module_from_spec(_spec)
        sys.modules["control_logic"] = _mod
        _spec.loader.exec_module(_mod)

from control_logic.config import ControlConfig  # noqa: E402
from control_logic.mqtt_client import InMemoryMQTTClient  # noqa: E402
from control_logic.orchestrator import ControlOrchestrator  # noqa: E402
from control_logic.path_planner import make_stop_plan  # noqa: E402
from control_logic.state_machine import FSMState  # noqa: E402

START_PLAN_ID = 1764700001


def _make_orch() -> ControlOrchestrator:
    """
    함수이름: _make_orch
    기능: Mock MQTT, 고정 시작 plan_id를 쓰는 테스트용 관제 오케스트레이터를 만들고 t=0에 출발시킵니다.
    인자:
        없음
    리턴값:
        ControlOrchestrator: 출발 계획을 이미 1건 송신한 오케스트레이터
    """
    cfg = ControlConfig(web_stream_enabled=False, record_video=False, display_enabled=False)
    orch = ControlOrchestrator(config=cfg, use_mock_mqtt=True)
    orch.plan_tracker._next_plan_id = START_PLAN_ID
    orch.start(now=0.0)
    return orch


class TestV07PlanPayload(unittest.TestCase):
    """
    클래스이름: TestV07PlanPayload
    기능: v0.7 명령 페이로드 형식과 설정 기본값을 검증합니다.
    주요속성:
        없음
    """

    def test_defaults_ring_buffer_and_timeouts(self) -> None:
        """
        함수이름: test_defaults_ring_buffer_and_timeouts
        기능: 링버퍼 5칸, COMM_TIMEOUT 1.5초, 계획 미반영 2.5초, 연속 실패 3회 기본값을 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig()
        self.assertEqual(cfg.ring_buffer_size, 5)
        self.assertAlmostEqual(cfg.status_poll_interval, 0.2)
        self.assertAlmostEqual(cfg.comm_timeout, 1.5)
        self.assertAlmostEqual(cfg.plan_ack_timeout, 2.5)
        self.assertEqual(cfg.plan_max_failures, 3)

    def test_plan_id_base_node_seq_and_stop_without_id(self) -> None:
        """
        함수이름: test_plan_id_base_node_seq_and_stop_without_id
        기능: 출발 계획에 plan_id(시작값)와 base_node_seq=0이 실리고, 다음 PATH는 +1 번호와 송신 직전 최신 node_seq를,
              STOP은 plan_id 없이 나가는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        orch = _make_orch()
        mock: InMemoryMQTTClient = orch.mqtt  # type: ignore[assignment]
        first = mock.published_payloads[0]
        self.assertEqual(first["cmd_type"], "PATH")
        self.assertEqual(first["plan_id"], START_PLAN_ID)
        self.assertEqual(first["base_node_seq"], 0)

        first_node = first["nodes"][0]
        mock.inject_car_status("MOVING", passed_node=first_node, timestamp=0.4, node_seq=1,
                               plan_id=START_PLAN_ID)
        orch.fsm._dispatch(orch.planner.plan_forward(orch.graph.get_pose()), 0.5)
        second = mock.published_payloads[-1]
        self.assertEqual(second["plan_id"], START_PLAN_ID + 1)
        self.assertEqual(second["base_node_seq"], 1)

        orch.fsm._dispatch(make_stop_plan(), 0.6)
        stop = mock.published_payloads[-1]
        self.assertEqual(stop["cmd_type"], "STOP")
        self.assertNotIn("plan_id", stop)
        self.assertIsNone(orch.plan_tracker.pending)


class TestV07PlanConfirmation(unittest.TestCase):
    """
    클래스이름: TestV07PlanConfirmation
    기능: 파이카 상태(plan_id / last_reject / node_seq)에 따른 관제의 적용 확인·재계산·재전송·STOP 처리를 검증합니다.
    주요속성:
        없음
    """

    def test_applied_clears_pending(self) -> None:
        """
        함수이름: test_applied_clears_pending
        기능: 상태의 plan_id가 보낸 번호로 바뀌면 확인 대기가 해제되고 추가 송신이 없는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        orch = _make_orch()
        mock: InMemoryMQTTClient = orch.mqtt  # type: ignore[assignment]
        mock.inject_car_status("MOVING", timestamp=0.1, node_seq=0, plan_id=START_PLAN_ID)
        out = orch.fsm.step(now=0.2)
        self.assertIsNone(orch.plan_tracker.pending)
        self.assertEqual(orch.plan_tracker.failures, 0)
        self.assertIsNone(out.dispatched_plan)
        self.assertEqual(len(mock.published_payloads), 1)

    def test_stale_reject_rolls_back_pose_and_replans_from_latest(self) -> None:
        """
        함수이름: test_stale_reject_rolls_back_pose_and_replans_from_latest
        기능: (v0.7 시나리오 2 변형) 우회 계획을 보내는 사이 파이카가 기존 계획대로 교차로를 지나
              STALE_BASE_NODE_SEQ로 거부하면, 관제가 위치 추적을 기존 계획 기준으로 되돌리고
              최신 node_seq 기준 새 번호로 재계산하는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        orch = _make_orch()
        mock: InMemoryMQTTClient = orch.mqtt  # type: ignore[assignment]
        plan_a = mock.published_payloads[0]
        nodes_a = plan_a["nodes"]
        mock.inject_car_status("MOVING", timestamp=0.1, node_seq=0, plan_id=START_PLAN_ID)
        orch.fsm.step(now=0.2)

        # A 경로의 두 번째 섹터(nodes[0]-nodes[1])를 막아 우회 계획 B 송신 유도 (파이카는 아직 첫 섹터 주행 중)
        orch.graph.set_sector_blocked_direct(nodes_a[0], nodes_a[1], True)
        out_b = orch.fsm.step(map_changed=True, now=0.4)
        self.assertIsNotNone(out_b.dispatched_plan)
        plan_b = mock.published_payloads[-1]
        self.assertEqual(plan_b["plan_id"], START_PLAN_ID + 1)
        self.assertEqual(plan_b["base_node_seq"], 0)

        # 파이카는 B를 받기 전 nodes_a[0]에 도착해 A의 행동을 실행 -> node_seq 1, B는 STALE로 거부
        mock.inject_car_status(
            "MOVING", passed_node=nodes_a[0], timestamp=0.5, node_seq=1, plan_id=START_PLAN_ID,
            last_reject={"plan_id": START_PLAN_ID + 1, "reason": "STALE_BASE_NODE_SEQ"},
        )
        out_c = orch.fsm.step(now=0.6)
        self.assertEqual(out_c.reason, "PLAN_REPLAN_PATH")

        pose = orch.graph.get_pose()
        self.assertEqual(pose.curr_node, nodes_a[0])
        self.assertEqual(pose.next_node, nodes_a[1])
        self.assertIsNotNone(pose.active_sector)

        plan_c = mock.published_payloads[-1]
        self.assertEqual(plan_c["plan_id"], START_PLAN_ID + 2)
        self.assertEqual(plan_c["base_node_seq"], 1)
        self.assertEqual(plan_c["start_cmd"], "S")
        self.assertEqual(plan_c["nodes"][0], nodes_a[1])
        self.assertEqual(orch.plan_tracker.failures, 1)

    def test_lost_plan_resent_with_new_id(self) -> None:
        """
        함수이름: test_lost_plan_resent_with_new_id
        기능: 2.5초 동안 적용·거부 확인이 없고 그 사이 교차로를 지나지 않았으면 같은 계획을 새 plan_id로 재전송하는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        orch = _make_orch()
        mock: InMemoryMQTTClient = orch.mqtt  # type: ignore[assignment]
        first = mock.published_payloads[0]
        mock.inject_car_status("STOP", timestamp=0.5, node_seq=0, plan_id=None, reports_plan=True)
        self.assertIsNone(orch.fsm.step(now=2.0).dispatched_plan)
        mock.inject_car_status("STOP", timestamp=2.4, node_seq=0, plan_id=None, reports_plan=True)
        out = orch.fsm.step(now=2.6)
        self.assertEqual(out.reason, "PLAN_RESEND")
        resent = mock.published_payloads[-1]
        self.assertEqual(resent["plan_id"], START_PLAN_ID + 1)
        self.assertEqual(resent["nodes"], first["nodes"])
        self.assertEqual(resent["start_cmd"], first["start_cmd"])
        self.assertEqual(resent["base_node_seq"], 0)

    def test_busy_junction_entry_waits_for_node_seq_increase(self) -> None:
        """
        함수이름: test_busy_junction_entry_waits_for_node_seq_increase
        기능: BUSY_JUNCTION_ENTRY 거부는 즉시 재계산하지 않고(유실 타이머도 멈춤),
              교차로를 지난 상태(node_seq 증가)를 받은 뒤 최신 node_seq 기준으로 재계산하는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        orch = _make_orch()
        mock: InMemoryMQTTClient = orch.mqtt  # type: ignore[assignment]
        nodes_a = mock.published_payloads[0]["nodes"]
        mock.inject_car_status("MOVING", timestamp=0.1, node_seq=0, plan_id=START_PLAN_ID)
        orch.fsm.step(now=0.2)
        orch.graph.set_sector_blocked_direct(nodes_a[0], nodes_a[1], True)
        orch.fsm.step(map_changed=True, now=0.4)
        busy_id = mock.published_payloads[-1]["plan_id"]
        count = len(mock.published_payloads)

        reject = {"plan_id": busy_id, "reason": "BUSY_JUNCTION_ENTRY"}
        mock.inject_car_status("MOVING", timestamp=0.5, node_seq=0, plan_id=START_PLAN_ID, last_reject=reject)
        self.assertIsNone(orch.fsm.step(now=0.6).dispatched_plan)
        self.assertIsNone(orch.fsm.step(now=4.0).dispatched_plan)
        self.assertEqual(len(mock.published_payloads), count)

        mock.inject_car_status("MOVING", passed_node=nodes_a[0], timestamp=4.1, node_seq=1,
                               plan_id=START_PLAN_ID, last_reject=reject)
        out = orch.fsm.step(now=4.2)
        self.assertEqual(out.reason, "PLAN_REPLAN_PATH")
        self.assertEqual(mock.published_payloads[-1]["base_node_seq"], 1)

    def test_three_consecutive_failures_send_stop_and_hold(self) -> None:
        """
        함수이름: test_three_consecutive_failures_send_stop_and_hold
        기능: 유실이 연속 3회 이어지면 STOP을 보내고 BLOCKED_WAIT에서 링버퍼 STOP 포화(정지 확인) 전까지
              새 계획을 보내지 않으며, 포화 후에는 다시 경로를 보내는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        orch = _make_orch()
        mock: InMemoryMQTTClient = orch.mqtt  # type: ignore[assignment]
        t = 0.0
        events = []
        for _ in range(3):
            t += 2.6
            mock.inject_car_status("MOVING", timestamp=t - 0.1, node_seq=0, plan_id=None, reports_plan=True)
            events.append(orch.fsm.step(now=t).reason)
        self.assertEqual(events, ["PLAN_RESEND", "PLAN_RESEND", "PLAN_GIVEUP_STOP"])
        self.assertEqual(mock.published_payloads[-1]["cmd_type"], "STOP")
        self.assertEqual(orch.fsm.state, FSMState.BLOCKED_WAIT)
        self.assertEqual(orch.plan_tracker.failures, 0)

        count = len(mock.published_payloads)
        for _ in range(4):
            t += 0.2
            mock.inject_car_status("STOP", timestamp=t, node_seq=0, plan_id=None, reports_plan=True)
            self.assertEqual(orch.fsm.step(now=t).reason, "PLAN_GIVEUP_HOLD")
        self.assertEqual(len(mock.published_payloads), count)

        t += 0.2
        mock.inject_car_status("STOP", timestamp=t, node_seq=0, plan_id=None, reports_plan=True)
        out = orch.fsm.step(now=t)
        self.assertEqual(out.reason, "BLOCKED_CLEARED")
        self.assertEqual(mock.published_payloads[-1]["cmd_type"], "PATH")


if __name__ == "__main__":
    unittest.main()
