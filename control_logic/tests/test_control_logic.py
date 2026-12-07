"""
모듈이름: test_control_logic.py
역할: 관제 핵심 로직의 모든 모듈(이중 ROI, 링버퍼, 경로 탐색기, 상태 머신, 비전/MQTT 크로스체크)과
      프로젝트 전체 코딩 주석 컨벤션(모듈/클래스/함수) 준수 여부를 자동 검증하는 단위·시나리오 테스트 스위트입니다.
주요구성:
    - VirtualPiCarSimulator (클래스): 파이카의 단일 명령 실행 로직(start_cmd + 교차로 commands) 모사 검증기
    - TestDualROIModules (테스트클래스): 하드코딩 및 호모그래피 ROI 생성·비중첩·JSON 직렬화 검증
    - TestRingBufferTiming (테스트클래스): 발행/폴링 주기 차이 보정 및 끊김·복원 검증
    - TestPathPlannerAndUnifiedProtocol (테스트클래스): 전진·1칸 후진·연속 2칸 후진 경로 변환 및 완주 검증
    - TestHeadingAwareStart (테스트클래스): 같은 길이 경로 중 정면 방향 출발 우선 검증
    - TestFSMAndVisionTrackingScenarios (테스트클래스): FSM 상태 전이, 기진입 섹터 예외, 완전 고립, 크로스체크 검증
    - TestCodingConventionDocstrings (테스트클래스): AST 기반 전 파일 모듈/클래스/함수 주석 규격 자동 검사
연동모듈:
    - control_logic 패키지 하위 전체 모듈
"""

from __future__ import annotations

import ast
import http.client
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest

# control_logic 폴더 안에서 단독으로 `python -m unittest discover -s tests -v` 실행 지원
_PKG_ROOT = Path(__file__).resolve().parent.parent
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

from control_logic.config import ControlConfig, NODE_COORDS
from control_logic.demo_simulator import SimulatedVisionSource
from control_logic.main import run_control_pipeline
from control_logic.map_graph import MapGraph, OPPOSITE_HEADING
from control_logic.mqtt_client import InMemoryMQTTClient
from control_logic.onnx_vision_source import (
    PiCameraONNXVisionSource,
    compute_letterbox_meta,
    parse_onnx_names_metadata,
    postprocess_yolo_predictions,
    resolve_target_class_ids,
)
from control_logic.orchestrator import ControlOrchestrator
from control_logic.path_planner import PathPlan, PathPlanner, TURN_LEFT, TURN_RIGHT
from control_logic.ring_buffer import StatusRingBuffer
from control_logic.roi_hardcoded import HardcodedROIProvider
from control_logic.roi_homography import HomographyROIProvider
from control_logic.state_machine import ControlStateMachine, FSMState
from control_logic.vision_interface import VisionInferencePacket
from control_logic.visualizer import ControlVisualizer


class VirtualPiCarSimulator:
    """
    클래스이름: VirtualPiCarSimulator
    기능: 파이카 측의 예외 없는 단일 명령 처리 규칙(수신 즉시 start_cmd 실행 + 교차로마다 commands[i] 실행)을
          그대로 모사하여, 관제가 발행한 PathPlan이 트랙 이탈이나 차단 구간 침범 없이 완주하는지 검증하는 클래스입니다.
    주요속성:
        curr_node (str): 현재 위치한(또는 직전 통과한) 교차로 노드 ID
        heading (str): 현재 차체 정면 방위 ("N" | "S" | "E" | "W")
        next_node (str | None): 섹터 중간 출발 시 전방 교차로 ID (교차로 위면 None)
        drive_mode (str): 현재 모터 구동 상태 ("F": 전진 | "B": 직선 후진 | "STOP": 정지)
        visited_nodes (list[str]): 주행 중 실제 방문한 교차로 이력 리스트
    주요메서드:
        execute_cmd: 단일 제어 명령(S/L/R/B/P) 수행
        run_plan_to_stop: PathPlan 전체를 정지 시점까지 가상 주행 및 정합성 단언(assert)
    """

    def __init__(
        self, curr_node: str, heading: str, next_node: str | None = None
    ) -> None:
        """
        함수이름: __init__
        기능: 가상 파이카 시뮬레이터의 초기 위치, 차체 정면 방향 및 구동 상태를 초기화합니다.
        인자:
            curr_node (str): 초기 위치한(또는 방금 통과한) 교차로 노드 ID
            heading (str): 초기 차체 정면 방향 ("N" | "S" | "E" | "W")
            next_node (str | None): 섹터 중간에 위치할 경우 전방 교차로 ID (교차로 위면 None)
        리턴값:
            None: 반환값 없음
        """
        self.curr_node = curr_node
        self.heading = heading
        self.next_node = next_node
        self.drive_mode: str = "STOP"
        self.visited_nodes: list[str] = []

    def _neighbor_in_dir(self, node: str, direction: str) -> str:
        """
        함수이름: _neighbor_in_dir
        기능: 특정 노드에서 주어진 방위(N/S/E/W)로 한 칸 이동했을 때 도착하는 인접 노드 ID를 반환합니다.
        인자:
            node (str): 기준 노드 ID
            direction (str): 이동할 방위 문자열 ("N" | "S" | "E" | "W")
        리턴값:
            str: 인접한 노드 ID (격자 밖으로 이탈 시 AssertionError 발생)
        """
        r, c = NODE_COORDS[node]
        deltas = {"N": (-1, 0), "S": (1, 0), "E": (0, 1), "W": (0, -1)}
        dr, dc = deltas[direction]
        target = (r + dr, c + dc)
        for nid, rc in NODE_COORDS.items():
            if rc == target:
                return nid
        raise AssertionError(f"{node}에서 {direction} 방향에 노드가 존재하지 않습니다 (트랙 이탈!).")

    def execute_cmd(self, cmd: str) -> None:
        """
        함수이름: execute_cmd
        기능: 단일 제어 명령어(S/L/R/B/P)에 따라 가상 파이카의 차체 방향과 전진/후진/정지 모드를 변경합니다.
        인자:
            cmd (str): 수행할 단일 명령어 문자열 ("S" | "L" | "R" | "B" | "P")
        리턴값:
            None: 반환값 없음
        """
        if cmd == "P":
            self.drive_mode = "STOP"
        elif cmd == "S":
            self.drive_mode = "F"
        elif cmd == "L":
            assert self.next_node is None, "회전(L)은 반드시 교차로 위에서만 수행되어야 합니다!"
            self.heading = TURN_LEFT[self.heading]
            self.drive_mode = "F"
        elif cmd == "R":
            assert self.next_node is None, "회전(R)은 반드시 교차로 위에서만 수행되어야 합니다!"
            self.heading = TURN_RIGHT[self.heading]
            self.drive_mode = "F"
        elif cmd == "B":
            self.drive_mode = "B"
        else:
            raise ValueError(f"알 수 없는 명령: {cmd}")

    def run_plan_to_stop(self, plan: PathPlan, graph: MapGraph) -> list[str]:
        """
        함수이름: run_plan_to_stop
        기능: 관제가 생성한 PathPlan을 수신하여 정지(P)할 때까지 교차로 감지 및 명령 큐 소비를 시뮬레이션합니다.
        인자:
            plan (PathPlan): 관제로부터 수신된 통합 경로 명령 객체
            graph (MapGraph): 장애물 충돌 여부를 검증할 맵 그래프 객체
        리턴값:
            list[str]: 주행 중 순서대로 밟고 지나간 교차로 노드 ID 리스트
        """
        queue = list(zip(plan.nodes, plan.commands))
        self.execute_cmd(plan.start_cmd)

        steps = 0
        while self.drive_mode != "STOP":
            steps += 1
            if steps > 30:
                raise AssertionError("무한 루프 감지")

            if self.next_node is not None:
                arrived = self.next_node if self.drive_mode == "F" else self.curr_node
                self.curr_node = arrived
                self.next_node = None
            else:
                move_dir = (
                    self.heading
                    if self.drive_mode == "F"
                    else OPPOSITE_HEADING[self.heading]
                )
                nxt = self._neighbor_in_dir(self.curr_node, move_dir)
                assert graph.is_edge_traversable(
                    self.curr_node, nxt, ignore_active_sector=False
                ), f"차단된 구간 주행 시도: {self.curr_node} -> {nxt}"
                self.curr_node = nxt

            assert not graph.is_node_blocked(
                self.curr_node
            ), f"차단된 교차로 진입: {self.curr_node}"
            self.visited_nodes.append(self.curr_node)

            assert queue, f"교차로 {self.curr_node} 도착 시 큐가 비어 있음!"
            expected_node, next_action = queue.pop(0)
            assert (
                expected_node == self.curr_node
            ), f"노드 불일치! 기대={expected_node}, 실제 도착={self.curr_node}"
            self.execute_cmd(next_action)

        assert not queue, f"정지 후 미소진 명령 잔존: {queue}"
        return self.visited_nodes


class TestDualROIModules(unittest.TestCase):
    """
    클래스이름: TestDualROIModules
    기능: 하드코딩 ROI 모듈(HardcodedROIProvider)과 4점 원근 변환 ROI 모듈(HomographyROIProvider)의
          영역 개수, 상호 비중첩성, 사다리꼴 왜곡 보정 및 JSON 저장/복원을 검증하는 테스트 클래스입니다.
    주요속성:
        없음 (unittest.TestCase 기본 속성 상속)
    """

    def test_hardcoded_and_homography_counts_and_disjointness(self) -> None:
        """
        함수이름: test_hardcoded_and_homography_counts_and_disjointness
        기능: 하드코딩 및 호모그래피 두 ROI 모듈이 각각 12개 노드와 17개 섹터를 상호 비중첩으로 생성하는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        hc_map = HardcodedROIProvider().build_roi_map()
        hm_map = HomographyROIProvider(json_path=None).build_roi_map()

        for name, rmap in (("HARDCODED", hc_map), ("HOMOGRAPHY", hm_map)):
            self.assertEqual(len(rmap.node_rois), 12, name)
            self.assertEqual(len(rmap.sector_rois), 17, name)

            for nid, roi in rmap.node_rois.items():
                cx, cy = roi.center
                bbox = (cx - 2, cy - 2, cx + 2, cy + 2)
                self.assertEqual(rmap.find_matching_nodes([bbox]), [nid])
                self.assertEqual(rmap.find_matching_sectors([bbox]), [])

            for sid, roi in rmap.sector_rois.items():
                cx, cy = roi.center
                bbox = (cx - 2, cy - 2, cx + 2, cy + 2)
                self.assertEqual(rmap.find_matching_sectors([bbox]), [sid])
                self.assertEqual(rmap.find_matching_nodes([bbox]), [])

    def test_homography_perspective_skew_and_json_roundtrip(self) -> None:
        """
        함수이름: test_homography_perspective_skew_and_json_roundtrip
        기능: 사다리꼴 원근 왜곡 모서리 좌표에서의 자동 그리드 생성과 JSON 직렬화/복원 정합성을 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        skewed_corners = {
            "N1": (130.0, 70.0),
            "N4": (510.0, 75.0),
            "N12": (590.0, 420.0),
            "N9": (60.0, 415.0),
        }
        provider = HomographyROIProvider(outer_corners=skewed_corners, json_path=None)
        skewed_map = provider.build_roi_map()
        self.assertEqual(len(skewed_map.node_rois), 12)
        self.assertEqual(len(skewed_map.sector_rois), 17)

        with tempfile.TemporaryDirectory() as tmpdir:
            json_file = Path(tmpdir) / "roi_test.json"
            provider.save_to_json(skewed_map, json_file, skewed_corners)
            loaded = HomographyROIProvider(json_path=json_file).build_roi_map()
            self.assertEqual(
                loaded.node_rois["N6"].polygon, skewed_map.node_rois["N6"].polygon
            )
            self.assertEqual(
                loaded.sector_rois["S_N6_N7"].polygon,
                skewed_map.sector_rois["S_N6_N7"].polygon,
            )

    def test_no_overlap_with_physical_set_storage_boxes(self) -> None:
        """
        함수이름: test_no_overlap_with_physical_set_storage_boxes
        기능: 시연 세트장 탑뷰 스냅샷(1024x768)에 배치된 6개 적치 구역 박스가
              하드코딩 및 호모그래피 29개 ROI와 단 하나도 겹치지 않는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        storage_boxes = [
            (182.0, 194.0, 274.0, 286.0),  # 상단 좌측 적치 구역 (실측 ONNX 박스)
            (481.0, 206.0, 558.0, 294.0),  # 상단 중앙 적치 구역
            (766.0, 204.0, 852.0, 292.0),  # 상단 우측 적치 구역
            (174.0, 496.0, 265.0, 588.0),  # 하단 좌측 적치 구역
            (471.0, 505.0, 549.0, 586.0),  # 하단 중앙 적치 구역
            (758.0, 508.0, 845.0, 598.0),  # 하단 우측 적치 구역
        ]
        for mode_name, rmap in (
            ("HARDCODED", HardcodedROIProvider().build_roi_map()),
            ("HOMOGRAPHY", HomographyROIProvider(json_path=None).build_roi_map()),
        ):
            self.assertEqual(
                rmap.find_matching_nodes(storage_boxes, hit_mode="CORNERS_OR_CENTER"),
                [],
                f"{mode_name} 모드에서 적치 구역 박스가 노드 ROI와 침범했습니다.",
            )
            self.assertEqual(
                rmap.find_matching_sectors(storage_boxes, hit_mode="CORNERS_OR_CENTER"),
                [],
                f"{mode_name} 모드에서 적치 구역 박스가 섹터 ROI와 침범했습니다.",
            )

    def test_octagon_nodes_and_mitered_sector_corner_coverage(self) -> None:
        """
        함수이름: test_octagon_nodes_and_mitered_sector_corner_coverage
        기능: 12개 정팔각형(8꼭짓점) 노드와 17개 맞물림 섹터가 빈 교차 공간 없이 구성되며,
              교차로 편향 배치 장애물이 CORNERS_OR_CENTER 모드로 인접 섹터/노드를 정확히 차단하는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig()
        graph = MapGraph(cfg)

        for nid, roi in graph.roi_map.node_rois.items():
            self.assertEqual(len(roi.polygon), 8, f"{nid} 노드가 정팔각형(8점)이 아닙니다.")
        for sid, sroi in graph.roi_map.sector_rois.items():
            self.assertEqual(len(sroi.polygon), 12, f"{sid} 섹터가 대칭 12각 다각형이 아닙니다.")

        # N6 중심(366, 393)에서 북동쪽으로 치우친 60x60 장애물 박스 -> CORNERS_OR_CENTER로 N6 + S_N2_N6 + S_N6_N7 동시 차단 확인
        skewed_obs = [(360.0, 340.0, 420.0, 400.0)]
        hit_nodes = graph.roi_map.find_matching_nodes(skewed_obs, hit_mode="CORNERS_OR_CENTER")
        hit_secs = graph.roi_map.find_matching_sectors(skewed_obs, hit_mode="CORNERS_OR_CENTER")
        self.assertIn("N6", hit_nodes)
        self.assertTrue({"S_N2_N6", "S_N6_N7"}.issubset(set(hit_secs)))


class TestRingBufferTiming(unittest.TestCase):
    """
    클래스이름: TestRingBufferTiming
    기능: 파이카 발행 주기(0.2~0.5초)와 관제 폴링 주기(0.2초) 차이 환경에서 COMM_TIMEOUT 기반
          STOP_SATURATED, DISCONNECTED, RECONNECTED 판정 정확성을 검증하는 테스트 클래스입니다.
    주요속성:
        없음 (unittest.TestCase 기본 속성 상속)
    """

    def test_stop_saturation_with_slower_publish_interval(self) -> None:
        """
        함수이름: test_stop_saturation_with_slower_publish_interval
        기능: 파이카 발행 간격이 관제 폴링 주기보다 길더라도 COMM_TIMEOUT 이내에는 NONE이 섞이지 않고
              정상적으로 STOP_SATURATED에 도달하는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        rb = StatusRingBuffer(size=4, comm_timeout=1.0)
        rb.record_rx("STOP", now=0.0)
        for idx, t in enumerate((0.2, 0.4, 0.6, 0.8)):
            snap = rb.tick(now=t)
            if idx < 3:
                self.assertFalse(snap.is_stop_saturated)
            else:
                self.assertTrue(snap.is_stop_saturated)
                self.assertEqual(snap.buffer, ("STOP", "STOP", "STOP", "STOP"))

    def test_disconnect_and_reconnect_detection(self) -> None:
        """
        함수이름: test_disconnect_and_reconnect_detection
        기능: COMM_TIMEOUT 초과 후 NONE 포화에 따른 DISCONNECTED 전환과 메시지 재수신 시
              RECONNECTED 플래그 발생을 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        rb = StatusRingBuffer(size=3, comm_timeout=1.0)
        rb.record_rx("MOVING", now=0.0)
        rb.tick(now=0.2)

        self.assertFalse(rb.tick(now=1.3).is_disconnected)
        self.assertFalse(rb.tick(now=1.5).is_disconnected)
        snap_disc = rb.tick(now=1.7)
        self.assertTrue(snap_disc.is_disconnected)
        self.assertEqual(snap_disc.buffer, ("NONE", "NONE", "NONE"))

        reconnected = rb.record_rx("STOP", now=2.0)
        self.assertTrue(reconnected)
        snap_rec = rb.tick(now=2.0)
        self.assertTrue(snap_rec.reconnected_just_now)
        self.assertFalse(snap_rec.is_disconnected)


class TestPathPlannerAndUnifiedProtocol(unittest.TestCase):
    """
    클래스이름: TestPathPlannerAndUnifiedProtocol
    기능: start_cmd + 교차로별 commands 1:1 매칭 프로토콜의 전진, 1칸 직선 후진+회전, 연속 2칸 후진+회전
          경로 생성과 가상 파이카 완주 정합성을 검증하는 테스트 클래스입니다.
    주요속성:
        cfg (ControlConfig): 테스트용 기본 관제 설정 객체
        graph (MapGraph): 테스트용 3x4 맵 그래프 인스턴스
        planner (PathPlanner): 테스트용 경로 탐색기 인스턴스
    """

    def setUp(self) -> None:
        """
        함수이름: setUp
        기능: 각 경로 변환 테스트 실행 전 기본 설정과 맵 그래프, 경로 탐색기를 초기화합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.cfg = ControlConfig(init_heading="E")
        self.graph = MapGraph(self.cfg)
        self.planner = PathPlanner(self.graph)

    def test_spec_example_forward_path(self) -> None:
        """
        함수이름: test_spec_example_forward_path
        기능: 명세서 3.1절 기본 경로(N2->N6->N7->N8->N12)의 명령어 변환 및 가상 파이카 완주를 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.graph.set_sector_blocked_direct("N2", "N3", True)
        self.graph.set_sector_blocked_direct("N1", "N5", True)
        self.graph.set_sector_blocked_direct("N6", "N10", True)
        self.graph.set_sector_blocked_direct("N7", "N11", True)

        pose = self.graph.get_pose()
        plan = self.planner.plan_forward(pose)
        self.assertIsNotNone(plan)
        assert plan is not None
        self.assertEqual(plan.start_cmd, "S")
        self.assertEqual(plan.nodes, ("N2", "N6", "N7", "N8", "N12"))
        self.assertEqual(plan.commands, ("R", "L", "S", "R", "P"))

        sim = VirtualPiCarSimulator(curr_node="N1", heading="E")
        visited = sim.run_plan_to_stop(plan, self.graph)
        self.assertEqual(visited[-1], "N12")

    def test_single_reverse_from_mid_sector_and_turn_left(self) -> None:
        """
        함수이름: test_single_reverse_from_mid_sector_and_turn_left
        기능: N2->N6 섹터 중간에서 N6 차단 시 N2로 직선 후진(Heading S 유지) 후 N3로 좌회전(L)하는
              통합 경로가 정확히 생성 및 실행되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.graph.set_node_blocked_direct("N6", True)
        pose = self.graph.set_agv_pose_for_test(
            curr_node="N2",
            heading="S",
            next_node="N6",
            node_history=["N1", "N2"],
        )
        plan = self.planner.plan_reverse_recovery(pose)
        self.assertEqual(plan.start_cmd, "B")
        self.assertEqual(plan.nodes[0], "N2")
        self.assertEqual(plan.nodes[1], "N3")
        self.assertEqual(plan.commands[0], "L")
        self.assertEqual(plan.commands[-1], "P")

        sim = VirtualPiCarSimulator(curr_node="N2", heading="S", next_node="N6")
        visited = sim.run_plan_to_stop(plan, self.graph)
        self.assertEqual(visited[0], "N2")
        self.assertEqual(visited[-1], "N12")

    def test_consecutive_two_step_reverse_and_reroute(self) -> None:
        """
        함수이름: test_consecutive_two_step_reverse_and_reroute
        기능: N2->N3 섹터 중간에서 N3·N6 모두 차단 시 N2를 거쳐 N1까지 연속 2칸 후진(B, B) 후
              N5 방향으로 우회전(R)하여 완주하는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.graph.set_node_blocked_direct("N3", True)
        self.graph.set_node_blocked_direct("N6", True)
        pose = self.graph.set_agv_pose_for_test(
            curr_node="N2",
            heading="E",
            next_node="N3",
            node_history=["N1", "N2"],
        )
        plan = self.planner.plan_reverse_recovery(pose)
        self.assertEqual(plan.start_cmd, "B")
        self.assertEqual(plan.nodes, ("N2", "N1", "N5", "N9", "N10", "N11", "N12"))
        self.assertEqual(plan.commands, ("B", "R", "S", "L", "S", "S", "P"))

        sim = VirtualPiCarSimulator(curr_node="N2", heading="E", next_node="N3")
        visited = sim.run_plan_to_stop(plan, self.graph)
        self.assertEqual(visited, ["N2", "N1", "N5", "N9", "N10", "N11", "N12"])


class TestHeadingAwareStart(unittest.TestCase):
    """
    클래스이름: TestHeadingAwareStart
    기능: 길이가 같은 최단 경로가 여럿일 때 차체 정면 방향(INIT_HEADING)으로 출발하는 경로를 고르는지 검증합니다.
    주요속성:
        없음
    """

    def test_init_heading_south_starts_straight_south(self) -> None:
        """
        함수이름: test_init_heading_south_starts_straight_south
        기능: N1에서 정면이 S이면 회전 없이(start_cmd=S) N5로 출발하고, E이면 N2로 출발하는지 확인합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        for heading, first_node in (("S", "N5"), ("E", "N2")):
            cfg = ControlConfig(init_heading=heading, web_stream_enabled=False, record_video=False)
            orch = ControlOrchestrator(config=cfg, use_mock_mqtt=True)
            orch.start(now=0.0)
            payload = orch.mqtt.published_payloads[0]  # type: ignore[attr-defined]
            self.assertEqual(payload["start_cmd"], "S")
            self.assertEqual(payload["nodes"][0], first_node)
            self.assertEqual(len(payload["nodes"]), 5)
            self.assertEqual(orch.graph.get_pose().heading, heading)


class TestFSMAndVisionTrackingScenarios(unittest.TestCase):
    """
    클래스이름: TestFSMAndVisionTrackingScenarios
    기능: 기진입 섹터 예외 처리, 우회 대기(DETOUR_WAIT), 완전 고립 시 직전 노드 대기 후 경로 개방 자동 연계,
          관제 비전 주 위치 추적 및 MQTT 크로스체크/폴백 시나리오를 검증하는 테스트 클래스입니다.
    주요속성:
        없음 (각 테스트 메서드 내 독립 환경 생성)
    """

    def test_active_sector_obstacle_ignored_by_planner(self) -> None:
        """
        함수이름: test_active_sector_obstacle_ignored_by_planner
        기능: 파이카가 이미 진입한 섹터 내부의 돌발 장애물은 오버레이용 원시 상태에만 기록되고
              관제 경로 탐색에서는 예외 처리되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig(obstacle_on_frames=2, obstacle_off_frames=2)
        graph = MapGraph(cfg)
        planner = PathPlanner(graph)

        pose = graph.set_agv_pose_for_test(curr_node="N1", heading="E", next_node="N2")
        c_sec = graph.roi_map.sector_rois["S_N1_N2"].center
        obs = [(c_sec[0] - 5, c_sec[1] - 5, c_sec[0] + 5, c_sec[1] + 5)]

        graph.update_obstacles(obs)
        changed = graph.update_obstacles(obs)
        self.assertTrue(changed)
        self.assertIn("S_N1_N2", graph.get_blocked_sectors(raw=True))
        self.assertFalse(graph.is_sector_blocked("S_N1_N2", ignore_active_sector=True))
        self.assertIsNotNone(planner.plan_forward(pose))

    def test_detour_wait_early_clear_and_stop_saturation(self) -> None:
        """
        함수이름: test_detour_wait_early_clear_and_stop_saturation
        기능: +2 섹터 우회 발생 시 즉시 STOP 송신 및 DETOUR_WAIT 진입 후, STOP 포화 시점에
              보류된 우회 경로가 전송되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig(ring_buffer_size=3, detour_threshold=2)
        graph = MapGraph(cfg)
        planner = PathPlanner(graph)
        rb = StatusRingBuffer(size=3, comm_timeout=1.0)
        fsm = ControlStateMachine(cfg, graph, planner, rb)

        # 출발 직후 차량은 S_N1_N2 섹터 주행 중 (기존 경로: N2->N3->N4->N8->N12, 잔여 5섹터)
        fsm.start(now=0.0)
        self.assertEqual(fsm.state, FSMState.NORMAL)
        self.assertEqual(len(fsm.active_plan_nodes), 5)

        # 전방의 N3, N7, S_N6_N10이 막히면 유일한 전방 경로는 N2->N6->N5->N9->N10->N11->N12 (7섹터, +2 증가!)
        # -> 즉시 STOP 전송 및 DETOUR_WAIT 진입!
        graph.set_node_blocked_direct("N3", True)
        graph.set_node_blocked_direct("N7", True)
        graph.set_sector_blocked_direct("N6", "N10", True)
        rb.record_rx("STOP", now=0.2)
        out1 = fsm.step(map_changed=True, poll_ring_buffer=True, now=0.2)
        self.assertEqual(out1.curr_state, FSMState.DETOUR_WAIT)
        assert out1.dispatched_plan is not None
        self.assertEqual(out1.dispatched_plan.cmd_type, "STOP")

        # 정지 포화 달성(총 3틱) 시 보류된 7섹터 전방 우회 경로(start_cmd="S") 전송 및 NORMAL 복귀!
        rb.record_rx("STOP", now=0.4)
        self.assertIsNone(fsm.step(poll_ring_buffer=True, now=0.4).dispatched_plan)
        self.assertIsNone(fsm.step(poll_ring_buffer=True, now=0.6).dispatched_plan)
        out_sat = fsm.step(poll_ring_buffer=True, now=0.8)
        self.assertEqual(out_sat.curr_state, FSMState.NORMAL)
        self.assertIsNotNone(out_sat.dispatched_plan)
        assert out_sat.dispatched_plan is not None
        self.assertEqual(out_sat.dispatched_plan.cmd_type, "PATH")
        self.assertEqual(out_sat.dispatched_plan.start_cmd, "S")
        self.assertEqual(out_sat.dispatched_plan.sector_count, 7)

    def test_complete_isolation_plan_a_then_natural_reverse_to_start(self) -> None:
        """
        함수이름: test_complete_isolation_plan_a_then_natural_reverse_to_start
        기능: 완전 고립 시 (a)안으로 직전 노드(N2)까지만 후진 정지하여 대기하다가, 후방(N1->N5) 경로가
              개방되면 자동으로 N2->N1 추가 후진(start_cmd='B') 포함 경로로 이어지는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig(ring_buffer_size=3, isolated_retreat_to_start=False)
        graph = MapGraph(cfg)
        planner = PathPlanner(graph)
        rb = StatusRingBuffer(size=3, comm_timeout=1.0)
        fsm = ControlStateMachine(cfg, graph, planner, rb)

        fsm.start(now=0.0)
        graph.set_agv_pose_for_test(
            curr_node="N2", heading="E", next_node="N3", node_history=["N1", "N2"]
        )
        fsm.step(poll_ring_buffer=False, now=0.1)

        graph.set_node_blocked_direct("N3", True)
        graph.set_node_blocked_direct("N6", True)
        graph.set_node_blocked_direct("N5", True)

        out_blk = fsm.step(map_changed=True, poll_ring_buffer=False, now=0.2)
        self.assertEqual(out_blk.curr_state, FSMState.BLOCKED_WAIT)
        assert out_blk.dispatched_plan is not None
        self.assertEqual(out_blk.dispatched_plan.cmd_type, "STOP")

        rb.record_rx("STOP", now=0.4)
        fsm.step(poll_ring_buffer=True, now=0.4)
        fsm.step(poll_ring_buffer=True, now=0.6)
        out_rev = fsm.step(poll_ring_buffer=True, now=0.8)
        self.assertEqual(out_rev.curr_state, FSMState.REVERSING)
        assert out_rev.dispatched_plan is not None
        self.assertEqual(out_rev.dispatched_plan.start_cmd, "B")
        self.assertEqual(out_rev.dispatched_plan.nodes, ("N2",))
        self.assertEqual(out_rev.dispatched_plan.commands, ("P",))

        graph.set_agv_pose_for_test(
            curr_node="N2", heading="E", next_node=None, node_history=["N1", "N2"]
        )
        out_park = fsm.step(poll_ring_buffer=True, now=1.0)
        self.assertEqual(out_park.curr_state, FSMState.BLOCKED_WAIT)

        graph.set_node_blocked_direct("N5", False)
        out_escape = fsm.step(map_changed=True, poll_ring_buffer=True, now=1.2)
        assert out_escape.dispatched_plan is not None
        self.assertEqual(out_escape.dispatched_plan.start_cmd, "B")
        self.assertEqual(
            out_escape.dispatched_plan.nodes,
            ("N1", "N5", "N9", "N10", "N11", "N12"),
        )
        self.assertEqual(
            out_escape.dispatched_plan.commands,
            ("R", "S", "L", "S", "S", "P"),
        )

    def test_vision_primary_tracking_and_mqtt_crosscheck(self) -> None:
        """
        함수이름: test_vision_primary_tracking_and_mqtt_crosscheck
        기능: 관제 비전 파이카 인식이 주 위치 기준으로 우선 적용되고, 비전 연속 미탐지 시에만
              MQTT passed_node 폴백이 수행되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig(
            agv_loc_on_frames=1,
            agv_vision_loss_frames=3,
            web_stream_enabled=False,
            record_video=False,
            display_enabled=False,
        )
        orch = ControlOrchestrator(config=cfg, use_mock_mqtt=True)
        mock_mqtt: InMemoryMQTTClient = orch.mqtt  # type: ignore[assignment]
        orch.start(now=10.0)

        n2_cx, n2_cy = orch.graph.roi_map.node_rois["N2"].center
        orch.process_vision_frame(
            VisionInferencePacket(
                frame=None,
                obstacle_bboxes=[],
                agv_bboxes=[(n2_cx - 10, n2_cy - 10, n2_cx + 10, n2_cy + 10)],
                timestamp=10.2,
            )
        )
        self.assertEqual(orch.graph.get_pose().curr_node, "N2")

        res_mismatch = orch.graph.crosscheck_mqtt_node("N1")
        assert res_mismatch is not None
        self.assertFalse(res_mismatch.matched)
        self.assertFalse(res_mismatch.fallback_applied)
        self.assertEqual(orch.graph.get_pose().curr_node, "N2")

        for i in range(3):
            orch.process_vision_frame(
                VisionInferencePacket(
                    frame=None,
                    obstacle_bboxes=[],
                    agv_bboxes=[],
                    timestamp=10.4 + 0.2 * i,
                )
            )
        mock_mqtt.inject_car_status("MOVING", passed_node="N6", timestamp=11.0)
        self.assertEqual(orch.graph.get_pose().curr_node, "N6")
        orch.shutdown()

    def test_mqtt_only_sector_inference_and_in_sector_stop_coexistence(self) -> None:
        """
        함수이름: test_mqtt_only_sector_inference_and_in_sector_stop_coexistence
        기능: 파이카 비전 학습 없이(agv_bboxes=[]) 직전 통과 노드(passed_node)만으로 기진입 섹터를 추론하고,
              기진입 섹터 돌발 장애물 발생 시 링버퍼 포화 전 치워지면 기존 경로 유지(선택 1),
              링버퍼 STOP 포화 시 후진+우회 경로 즉시 전송(선택 2)이 모두 정상 동작하는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig(
            obstacle_on_frames=2,
            obstacle_off_frames=2,
            ring_buffer_size=3,
            web_stream_enabled=False,
            record_video=False,
            display_enabled=False,
        )
        orch = ControlOrchestrator(config=cfg, use_mock_mqtt=True)
        mock_mqtt: InMemoryMQTTClient = orch.mqtt  # type: ignore[assignment]
        orch.start(now=0.0)

        # 1) 출발 직후 비전 없이도 첫 기진입 섹터(S_N1_N2)가 자동 추론되는지 확인
        self.assertEqual(orch.graph.get_pose().active_sector, "S_N1_N2")
        self.assertEqual(len(mock_mqtt.published_payloads), 1)

        # 2) 파이카가 N2 통과 보고(node_seq=1) -> 비전 없이 기진입 섹터가 S_N2_N3로 추론됨!
        mock_mqtt.inject_car_status("MOVING", passed_node="N2", timestamp=0.2, node_seq=1)
        orch.process_vision_frame(
            VisionInferencePacket(frame=None, obstacle_bboxes=[], agv_bboxes=[], timestamp=0.2)
        )
        self.assertEqual(orch.graph.get_pose().curr_node, "N2")
        self.assertEqual(orch.graph.get_pose().active_sector, "S_N2_N3")

        # 3) [선택 1 검증] 기진입 섹터(S_N2_N3)에 돌발 장애물이 생겨 천장 맵이 붉어지고 파이카가 STOP을 2번 보냈으나,
        #    링버퍼(크기 3)가 가득 차기 전 장애물이 치워져 파이카가 다시 MOVING으로 복귀 -> 새 명령 송신 없이 기존 경로 유지!
        s23_cx, s23_cy = orch.graph.roi_map.sector_rois["S_N2_N3"].center
        obs_s23 = [(s23_cx - 15.0, s23_cy - 15.0, s23_cx + 15.0, s23_cy + 15.0)]

        mock_mqtt.inject_car_status("STOP", passed_node="N2", timestamp=0.4, node_seq=1)
        orch.process_vision_frame(
            VisionInferencePacket(frame=None, obstacle_bboxes=obs_s23, agv_bboxes=[], timestamp=0.4)
        )
        mock_mqtt.inject_car_status("STOP", passed_node="N2", timestamp=0.6, node_seq=1)
        orch.process_vision_frame(
            VisionInferencePacket(frame=None, obstacle_bboxes=obs_s23, agv_bboxes=[], timestamp=0.6)
        )
        # S_N2_N3는 BLOCKED가 되었지만 아직 STOP 2칸(포화 전) -> 명령 추가 발행 없음!
        self.assertIn("S_N2_N3", orch.graph.get_blocked_sectors(raw=True))
        self.assertEqual(len(mock_mqtt.published_payloads), 1)

        # 장애물 제거 및 파이카 스스로 재출발(MOVING)
        mock_mqtt.inject_car_status("MOVING", passed_node="N2", timestamp=0.8, node_seq=1)
        orch.process_vision_frame(
            VisionInferencePacket(frame=None, obstacle_bboxes=[], agv_bboxes=[], timestamp=0.8)
        )
        self.assertEqual(orch.fsm.state, FSMState.NORMAL)
        self.assertEqual(len(mock_mqtt.published_payloads), 1)

        # 4) [선택 2 검증] 다시 S_N2_N3에서 장애물로 멈춰 이번에는 링버퍼 3칸이 모두 STOP으로 포화됨!
        for step_idx, t in enumerate((1.0, 1.2, 1.4)):
            mock_mqtt.inject_car_status("STOP", passed_node="N2", timestamp=t, node_seq=1)
            out = orch.process_vision_frame(
                VisionInferencePacket(frame=None, obstacle_bboxes=obs_s23, agv_bboxes=[], timestamp=t)
            )
            if step_idx == 2:
                self.assertEqual(out.curr_state, FSMState.REVERSING)

        # 직전 노드(N2)로 후진(start_cmd="B") 후 S_N2_N3를 피해 N6->N7->N8->N12로 우회하는 명령 발행 확인!
        self.assertEqual(len(mock_mqtt.published_payloads), 2)
        rev_payload = mock_mqtt.published_payloads[-1]
        self.assertEqual(rev_payload["start_cmd"], "B")
        self.assertEqual(rev_payload["nodes"], ["N2", "N6", "N7", "N8", "N12"])
        self.assertEqual(rev_payload["commands"], ["R", "L", "S", "R", "P"])

        # 5) 파이카가 후진하여 N2 복귀(node_seq=2) 후 N6->N7->N8->N12 통과 시 비전 없이도 ARRIVED 도달 확인!
        for seq_no, nid, t in ((2, "N2", 1.6), (3, "N6", 1.8), (4, "N7", 2.0), (5, "N8", 2.2)):
            mock_mqtt.inject_car_status("MOVING", passed_node=nid, timestamp=t, node_seq=seq_no)
            orch.process_vision_frame(
                VisionInferencePacket(frame=None, obstacle_bboxes=obs_s23, agv_bboxes=[], timestamp=t)
            )
        mock_mqtt.inject_car_status("STOP", passed_node="N12", timestamp=2.4, node_seq=6)
        final_out = orch.process_vision_frame(
            VisionInferencePacket(frame=None, obstacle_bboxes=obs_s23, agv_bboxes=[], timestamp=2.4)
        )
        self.assertEqual(final_out.curr_state, FSMState.ARRIVED)
        orch.shutdown()

    def test_end_to_end_main_pipeline_with_simulated_source(self) -> None:
        """
        함수이름: test_end_to_end_main_pipeline_with_simulated_source
        기능: main.py의 5단계 아키텍처 파이프라인(run_control_pipeline)을 SimulatedVisionSource와 연결하여
              출발부터 차단, 후진 우회, 목적지(N12) 도착까지 전 과정이 정상 완주되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        with tempfile.TemporaryDirectory() as tmpdir:
            import logging

            try:
                cfg = ControlConfig(
                    obstacle_on_frames=3,
                    obstacle_off_frames=3,
                    agv_loc_on_frames=1,
                    ring_buffer_size=4,
                    web_stream_enabled=False,
                    display_enabled=False,
                    record_video=False,
                    log_dir=Path(tmpdir),
                )
                roi_map = HardcodedROIProvider().build_roi_map()
                mock_mqtt = InMemoryMQTTClient(cfg)
                sim_source = SimulatedVisionSource(roi_map=roi_map, mock_mqtt=mock_mqtt)

                run_control_pipeline(
                    config=cfg,
                    vision_source=sim_source,
                    mqtt_client=mock_mqtt,
                    start_timestamp=sim_source.sim_time,
                )

                # 초기 출발 PATH -> N3 차단 STOP -> N2 후진+우회 통합 PATH 순서 검증
                self.assertEqual(len(mock_mqtt.published_payloads), 3)
                self.assertEqual(mock_mqtt.published_payloads[0]["start_cmd"], "S")
                self.assertEqual(mock_mqtt.published_payloads[1]["cmd_type"], "STOP")
                self.assertEqual(mock_mqtt.published_payloads[2]["start_cmd"], "B")
                self.assertEqual(
                    mock_mqtt.published_payloads[2]["nodes"],
                    ["N2", "N6", "N7", "N8", "N12"],
                )
                self.assertEqual(
                    mock_mqtt.published_payloads[2]["commands"],
                    ["R", "L", "S", "R", "P"],
                )
            finally:
                for h in list(logging.getLogger("control_logic").handlers):
                    h.close()
                    logging.getLogger("control_logic").removeHandler(h)

    def test_visualizer_hides_idle_rois_and_highlights_only_blocked_or_optimal_path(self) -> None:
        """
        함수이름: test_visualizer_hides_idle_rois_and_highlights_only_blocked_or_optimal_path
        기능: 기본 설정에서 개방(idle) 노드/섹터 와이어프레임이 숨김(False)으로 설정되어 있는지 확인하고,
              최적 경로 포함 구역(초록색 대상) 및 침입 차단 구역(붉은색 우선 대상) 선택 집합이 정확히 산출되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig(
            web_stream_enabled=False, display_enabled=False, record_video=False
        )
        self.assertFalse(cfg.show_idle_roi_wireframe)

        graph = MapGraph(cfg)
        planner = PathPlanner(graph)
        rb = StatusRingBuffer(size=3, comm_timeout=1.0)
        fsm = ControlStateMachine(cfg, graph, planner, rb)
        vis = ControlVisualizer(cfg, graph)

        # 1) 초기 출발(N1 -> N2 -> N3 -> N4 -> N8 -> N12): 최적 경로 5개 섹터와 6개 경유 노드만 선택됨
        step_init = fsm.start(now=0.0)
        path_sectors, path_nodes = vis._collect_optimal_path_rois(
            step_init.pose, fsm.active_plan_nodes
        )
        self.assertEqual(
            path_sectors,
            {"S_N1_N2", "S_N2_N3", "S_N3_N4", "S_N4_N8", "S_N8_N12"},
        )
        self.assertEqual(path_nodes, {"N1", "N2", "N3", "N4", "N8", "N12"})
        # 개방된 나머지 12개 섹터는 path_sectors에도 blocked_sectors에도 속하지 않아 화면에 그려지지 않음
        idle_sectors = (
            set(graph.roi_map.sector_rois.keys())
            - path_sectors
            - graph.get_blocked_sectors(raw=True)
        )
        self.assertEqual(len(idle_sectors), 12)

        # 2) 전방 N3 침입 감지 -> N3는 blocked_nodes(붉은색)에 포함되고, 최적 경로는 즉시 N2->N6->N7->N8->N12(초록색)로 전환됨
        graph.set_node_blocked_direct("N3", True)
        step_reroute = fsm.step(map_changed=True, poll_ring_buffer=False, now=0.2)
        reroute_sectors, reroute_nodes = vis._collect_optimal_path_rois(
            step_reroute.pose, fsm.active_plan_nodes
        )
        self.assertIn("N3", graph.get_blocked_nodes())
        self.assertNotIn("N3", reroute_nodes)
        self.assertEqual(
            reroute_sectors,
            {"S_N1_N2", "S_N2_N6", "S_N6_N7", "S_N7_N8", "S_N8_N12"},
        )

        # 3) 활성 경로가 비어 있는 상태(도착 또는 정지 대기)에서는 초록색 하이라이팅 대상이 비워짐
        empty_sectors, empty_nodes = vis._collect_optimal_path_rois(step_reroute.pose, [])
        self.assertEqual(empty_sectors, set())
        self.assertEqual(empty_nodes, set())
        vis.close()

    def test_control_web_streamer_mjpeg_and_status_endpoints(self) -> None:
        """
        함수이름: test_control_web_streamer_mjpeg_and_status_endpoints
        기능: 관제 ControlVisualizer 내장 MJPEG 웹 스트리머가 임시 로컬 포트에서
              /, /index.html, /status, /stream.mjpg 요청에 대해 정상 응답 및 JPEG 프레임을 송출하는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig(
            web_stream_enabled=True,
            web_stream_host="127.0.0.1",
            web_stream_port=0,
            display_enabled=False,
            record_video=False,
        )
        graph = MapGraph(cfg)
        planner = PathPlanner(graph)
        rb = StatusRingBuffer(size=4, comm_timeout=1.0)
        fsm = ControlStateMachine(cfg, graph, planner, rb)
        vis = ControlVisualizer(cfg, graph)

        try:
            self.assertTrue(vis.web_streamer.is_running)
            port = vis.web_streamer.bound_port
            self.assertGreater(port, 0)

            step_out = fsm.start(now=0.0)
            vis.render_and_record(
                frame=None,
                fsm_state=step_out.curr_state,
                pose=step_out.pose,
                ring_snapshot=step_out.ring_snapshot,
                active_plan=fsm.last_dispatched_plan,
                planned_remaining_nodes=fsm.active_plan_nodes,
            )
            if vis.web_streamer.buffer.frame_jpeg is None:
                vis.web_streamer.push_jpeg_bytes(b"\xff\xd8\xff\xd9")

            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3.0)
            conn.request("GET", "/")
            r_root = conn.getresponse()
            self.assertEqual(r_root.status, 301)
            self.assertEqual(r_root.getheader("Location"), "/index.html")
            r_root.read()

            conn.request("GET", "/index.html")
            r_idx = conn.getresponse()
            self.assertEqual(r_idx.status, 200)
            self.assertIn("stream.mjpg", r_idx.read().decode("utf-8"))

            conn.request("GET", "/status")
            r_st = conn.getresponse()
            self.assertEqual(r_st.status, 200)
            st_json = json.loads(r_st.read().decode("utf-8"))
            self.assertEqual(st_json["fsm_state"], "NORMAL")
            self.assertEqual(st_json["curr_node"], "N1")
            conn.close()

            sconn = http.client.HTTPConnection("127.0.0.1", port, timeout=3.0)
            sconn.request("GET", "/stream.mjpg")
            r_mjpg = sconn.getresponse()
            self.assertEqual(r_mjpg.status, 200)
            self.assertEqual(r_mjpg.fp.readline(), b"--FRAME\r\n")
            part_ctype = r_mjpg.fp.readline().decode("ascii")
            part_clen = r_mjpg.fp.readline().decode("ascii")
            self.assertEqual(r_mjpg.fp.readline(), b"\r\n")
            self.assertIn("image/jpeg", part_ctype)
            jpg_len = int(part_clen.split(":", 1)[1].strip())
            jpg_bytes = r_mjpg.fp.read(jpg_len)
            self.assertTrue(jpg_bytes.startswith(b"\xff\xd8"))
            self.assertTrue(jpg_bytes.endswith(b"\xff\xd9"))
            sconn.close()
        finally:
            vis.close()
            self.assertFalse(vis.web_streamer.is_running)


class TestONNXVisionSourceModule(unittest.TestCase):
    """
    클래스이름: TestONNXVisionSourceModule
    기능: onnx_int8_static_nodecode.onnx 가중치 규격(1x3x320x320 입력, 1x9x2100 출력)에 맞춘
          Letterbox 좌표 복원, 대상 장애물 클래스(human, box, forklift) 필터링, NMS 및
          PiCameraONNXVisionSource 파이프라인 연동을 검증하는 테스트 클래스입니다.
    주요속성:
        없음 (unittest.TestCase 기본 속성 상속)
    """

    def test_onnx_file_exists_and_target_classes_resolved(self) -> None:
        """
        함수이름: test_onnx_file_exists_and_target_classes_resolved
        기능: 기본 설정의 ONNX 가중치 파일 존재 여부를 확인하고, 모델 내장 5개 클래스 중
              human(0), box(1), forklift(3)만 장애물 ID로 정확히 매핑되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig()
        self.assertTrue(
            cfg.onnx_model_path.exists(),
            f"ONNX 파일이 존재하지 않습니다: {cfg.onnx_model_path}",
        )
        raw_meta = str(cfg.onnx_class_names)
        parsed = parse_onnx_names_metadata(raw_meta, cfg.onnx_class_names)
        obs_ids = resolve_target_class_ids(parsed, cfg.obstacle_class_names)
        agv_ids = resolve_target_class_ids(parsed, cfg.agv_class_names)

        expected_obs_ids = {
            cid
            for cid, name in cfg.onnx_class_names.items()
            if name in cfg.obstacle_class_names
        }
        expected_agv_ids = {
            cid
            for cid, name in cfg.onnx_class_names.items()
            if name in cfg.agv_class_names
        }
        self.assertEqual(obs_ids, expected_obs_ids)
        self.assertEqual(agv_ids, expected_agv_ids)

    def test_letterbox_unpad_nms_and_path_roi_hit(self) -> None:
        """
        함수이름: test_letterbox_unpad_nms_and_path_roi_hit
        기능: 1024x768 원본 프레임에서 320x320 Letterbox(상하 40px 패딩)로 추론된 [1, 9, N] 출력 텐서가
              정확히 원본 픽셀로 역변환되고, 비대상 클래스(pallet/obstacle) 제외 및 중복 박스 NMS 후
              실제 경로 섹터(S_N2_N3) 침입으로 판정되는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        cfg = ControlConfig(obstacle_on_frames=1, obstacle_off_frames=1)
        meta = compute_letterbox_meta(1024, 768, 320, 320)
        self.assertAlmostEqual(meta.scale, 0.3125)
        self.assertEqual((meta.new_w, meta.new_h), (320, 240))
        self.assertEqual((meta.pad_top, meta.pad_bottom), (40, 40))
        self.assertEqual((meta.pad_left, meta.pad_right), (0, 0))

        # 후보 5개 앵커 구성 (채널 9개: cx, cy, w, h, p_human, p_box, p_pallet, p_forklift, p_obstacle)
        # 1) S_N2_N3 중심(508, 102)의 human(cls 0, score 0.91): 320x320 공간에서 cx=158.75, cy=71.875, w=20, h=20
        # 2) 동일 위치 중복 human(cls 0, score 0.72) -> NMS로 억제되어야 함
        # 3) 적치 구역(TopMid: 518, 250) 위의 box(cls 1, score 0.88): cx=161.875, cy=118.125, w=18, h=18 -> 탐지는 되나 경로 밖!
        # 4) N6(366, 393) 위의 pallet(cls 2, score 0.95) -> 대상 클래스가 아니므로 무시되어야 함!
        # 5) N7(651, 396) 중심 내부의 소형 forklift(cls 3, score 0.85): cx=203.4375, cy=163.75, w=8, h=8 -> N7 단독 침입!
        anchors_rows = [
            [158.75, 71.875, 20.0, 20.0, 0.91, 0.02, 0.01, 0.01, 0.01],
            [159.25, 72.25, 20.0, 20.0, 0.72, 0.03, 0.01, 0.01, 0.01],
            [161.875, 118.125, 18.0, 18.0, 0.01, 0.88, 0.02, 0.01, 0.01],
            [114.375, 162.8125, 20.0, 20.0, 0.01, 0.01, 0.95, 0.01, 0.01],
            [203.4375, 163.75, 8.0, 8.0, 0.01, 0.01, 0.01, 0.85, 0.02],
        ]
        # 모델 실제 출력 형태인 [1, 9, N] 형태로 전치 구성
        raw_1x9xn = [[[anchors_rows[a][ch] for a in range(len(anchors_rows))] for ch in range(9)]]

        obs_boxes, agv_boxes = postprocess_yolo_predictions(
            raw_output=raw_1x9xn,
            meta=meta,
            conf_threshold=0.40,
            iou_threshold=0.45,
            obstacle_class_ids={0, 1, 3},
            agv_class_ids=set(),
            num_classes=5,
        )
        self.assertEqual(agv_boxes, [])
        # 중복 human 1개와 비대상 pallet 1개가 제외되어 총 3개(human, 적치구역 box, forklift)만 반환됨
        self.assertEqual(len(obs_boxes), 3)
        self.assertIn((476.0, 70.0, 540.0, 134.0), obs_boxes)

        # MapGraph에 반영 시 적치 구역 box는 무시되고 경로 상의 S_N2_N3(human)와 N7(forklift)만 정확히 차단됨!
        graph = MapGraph(cfg)
        graph.update_vision(obstacle_bboxes=obs_boxes, agv_bboxes=agv_boxes)
        self.assertEqual(graph.get_blocked_sectors(raw=True), {"S_N2_N3"})
        self.assertEqual(graph.get_blocked_nodes(), {"N7"})

    def test_picamera_onnx_vision_source_wrapper_and_close(self) -> None:
        """
        함수이름: test_picamera_onnx_vision_source_wrapper_and_close
        기능: PiCameraONNXVisionSource가 프레임 캡처기와 추론기를 결합해 VisionInferencePacket을 생성하고,
              스트림 종료 시 카메라 close()를 정상 호출하는지 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """

        class DummyGrabber:
            """
            클래스이름: DummyGrabber
            기능: 하드웨어 카메라 없이 고정 더미 프레임을 1회 반환하고 종료 상태를 기록하는 테스트용 캡처기입니다.
            주요속성:
                frames (list[object]): 반환 대기 중인 더미 프레임 목록
                closed (bool): close() 호출 여부 플래그
            """

            def __init__(self) -> None:
                """
                함수이름: __init__
                기능: 1개의 더미 프레임과 종료 상태 플래그를 초기화합니다.
                인자:
                    없음
                리턴값:
                    None: 반환값 없음
                """
                self.frames = ["DUMMY_BGR_FRAME"]
                self.closed = False

            def read_frame(self) -> object | None:
                """
                함수이름: read_frame
                기능: 남아 있는 더미 프레임을 하나 꺼내 반환하고 소진 시 None을 반환합니다.
                인자:
                    없음
                리턴값:
                    object | None: 더미 프레임 객체 또는 None
                """
                return self.frames.pop(0) if self.frames else None

            def close(self) -> None:
                """
                함수이름: close
                기능: 캡처기 종료 플래그를 True로 기록합니다.
                인자:
                    없음
                리턴값:
                    None: 반환값 없음
                """
                self.closed = True

        class DummyDetector:
            """
            클래스이름: DummyDetector
            기능: 입력 프레임에 대해 고정된 장애물 바운딩 박스와 빈 파이카 박스를 반환하는 테스트용 추론기입니다.
            주요속성:
                called_frames (list[object]): 추론 요청된 프레임 기록 리스트
            """

            def __init__(self) -> None:
                """
                함수이름: __init__
                기능: 호출 기록 리스트를 초기화합니다.
                인자:
                    없음
                리턴값:
                    None: 반환값 없음
                """
                self.called_frames: list[object] = []

            def infer_frame(
                self, bgr_frame: object
            ) -> tuple[list[tuple[float, float, float, float]], list[tuple[float, float, float, float]]]:
                """
                함수이름: infer_frame
                기능: 전달된 프레임을 기록하고 테스트용 장애물 좌표 1개를 반환합니다.
                인자:
                    bgr_frame (object): 입력 프레임 객체
                리턴값:
                    tuple[list[tuple[float, float, float, float]], list[tuple[float, float, float, float]]]: (장애물 박스 목록, 빈 파이카 박스 목록)
                """
                self.called_frames.append(bgr_frame)
                return [(488.0, 48.0, 552.0, 112.0)], []

        cfg = ControlConfig()
        grabber = DummyGrabber()
        detector = DummyDetector()
        source = PiCameraONNXVisionSource(
            config=cfg,
            grabber=grabber,  # type: ignore[arg-type]
            detector=detector,  # type: ignore[arg-type]
        )

        pkt = source.read_inference()
        assert pkt is not None
        self.assertEqual(pkt.frame, "DUMMY_BGR_FRAME")
        self.assertEqual(pkt.obstacle_bboxes, [(488.0, 48.0, 552.0, 112.0)])
        self.assertEqual(pkt.agv_bboxes, [])
        self.assertIsNone(source.read_inference())

        source.close()
        self.assertTrue(grabber.closed)


class TestCodingConventionDocstrings(unittest.TestCase):
    """
    클래스이름: TestCodingConventionDocstrings
    기능: 협업 가독성 유지를 위해 프로젝트 내 모든 파이썬 파일의 모듈 헤더, 클래스(데이터클래스·Enum·프로토콜 포함),
          함수 및 메서드가 정해진 주석 컨벤션 필수 항목을 모두 갖추었는지 AST로 자동 검증하는 테스트 클래스입니다.
    주요속성:
        없음 (unittest.TestCase 기본 속성 상속)
    """

    def test_all_modules_classes_and_functions_follow_convention(self) -> None:
        """
        함수이름: test_all_modules_classes_and_functions_follow_convention
        기능: control_logic 및 tests 하위 모든 파이썬 파일에 대해
              1) 모듈 Docstring (모듈이름 / 역할 / 주요구성)
              2) 클래스 Docstring (클래스이름 / 기능 / 주요속성)
              3) 함수·메서드 Docstring (함수이름 / 기능 / 인자 / 리턴값)
              필수 항목의 존재와 이름 일치 여부를 AST로 전수 검사합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        pkg_root = Path(__file__).resolve().parent.parent
        py_files = list(pkg_root.glob("*.py")) + list(
            (pkg_root / "tests").glob("*.py")
        )
        self.assertGreaterEqual(len(py_files), 15)
        module_keys = ("모듈이름:", "역할:", "주요구성:")
        class_keys = ("클래스이름:", "기능:", "주요속성:")
        func_keys = ("함수이름:", "기능:", "인자:", "리턴값:")

        for py_path in py_files:
            tree = ast.parse(py_path.read_text(encoding="utf-8"), filename=str(py_path))

            mod_doc = ast.get_docstring(tree) or ""
            for key in module_keys:
                self.assertIn(
                    key,
                    mod_doc,
                    f"{py_path.name} 모듈 상단 Docstring에 '{key}' 항목이 누락되었습니다.",
                )
            self.assertIn(
                f"모듈이름: {py_path.name}",
                mod_doc,
                f"{py_path.name} 모듈이름 표기가 실제 파일명과 일치하지 않습니다.",
            )

            for node in ast.walk(tree):
                if isinstance(node, ast.ClassDef):
                    cls_doc = ast.get_docstring(node) or ""
                    for key in class_keys:
                        self.assertIn(
                            key,
                            cls_doc,
                            f"{py_path.name}:{node.lineno} 클래스 '{node.name}'에 '{key}' 항목이 누락되었습니다.",
                        )
                    self.assertIn(
                        f"클래스이름: {node.name}",
                        cls_doc,
                        f"{py_path.name}:{node.lineno} 클래스이름 표기가 실제 이름('{node.name}')과 일치하지 않습니다.",
                    )
                elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    fn_doc = ast.get_docstring(node) or ""
                    for key in func_keys:
                        self.assertIn(
                            key,
                            fn_doc,
                            f"{py_path.name}:{node.lineno} 함수 '{node.name}'에 '{key}' 항목이 누락되었습니다.",
                        )
                    self.assertIn(
                        f"함수이름: {node.name}",
                        fn_doc,
                        f"{py_path.name}:{node.lineno} 함수이름 표기가 실제 이름('{node.name}')과 일치하지 않습니다.",
                    )


if __name__ == "__main__":
    unittest.main()
