"""
모듈이름: demo_simulator.py
역할: 실물 라즈베리파이 카메라 및 Mosquitto 브로커가 없는 개발/QA PC 환경에서
      전체 5단계 관제 아키텍처 파이프라인을 가상 장애물·차량 시나리오로 단독 검증하는 모듈입니다.
주요구성:
    - SimulatedVisionSource (클래스): 타임라인 시나리오에 맞춰 가상 추론 패킷과 MQTT 상태를 공급하는 소스
    - run_demo_simulation (함수): 정상 출발 -> N3 돌발 차단 -> N2 직선 후진 -> 우회 -> N12 완주 시뮬레이션 실행기
    - _point_to_bbox (함수): 중심 좌표를 바운딩 박스로 변환하는 보조 함수
연동모듈:
    - main.py (run_control_pipeline을 그대로 호출하여 실전 파이프라인 검증)
    - map_graph.py, mqtt_client.py, vision_interface.py
"""

from __future__ import annotations

import argparse
import importlib.util
from pathlib import Path
import sys
from typing import List, Optional, Sequence, Tuple

if __package__ in (None, ""):
    _pkg_dir = Path(__file__).resolve().parent
    if "control_logic" not in sys.modules:
        _spec = importlib.util.spec_from_file_location(
            "control_logic",
            _pkg_dir / "__init__.py",
            submodule_search_locations=[str(_pkg_dir)],
        )
        if _spec is not None and _spec.loader is not None:
            _mod = importlib.util.module_from_spec(_spec)
            sys.modules["control_logic"] = _mod
            _spec.loader.exec_module(_mod)
    __package__ = "control_logic"

from .config import ControlConfig
from .main import run_control_pipeline
from .mqtt_client import InMemoryMQTTClient
from .roi_base import BBox, Point2D, ROIMap
from .vision_interface import VisionInferencePacket, VisionSource


def _point_to_bbox(cx: float, cy: float, half: float = 12.0) -> BBox:
    """
    함수이름: _point_to_bbox
    기능: 중심 좌표 (cx, cy)와 반경(half)으로부터 정사각형 바운딩 박스 튜플을 생성합니다.
    인자:
        cx (float): 중심 X 좌표
        cy (float): 중심 Y 좌표
        half (float): 박스 가로/세로 절반 크기 (기본값: 12.0)
    리턴값:
        BBox: 생성된 (x1, y1, x2, y2) 바운딩 박스 튜플
    """
    return (cx - half, cy - half, cx + half, cy + half)


class SimulatedVisionSource(VisionSource):
    """
    클래스이름: SimulatedVisionSource
    기능: 미리 정의된 주행/장애물 타임라인 스텝을 순서대로 재생하면서 가상 파이카 MQTT 상태 보고와
          비전 추론 패킷(VisionInferencePacket)을 동시에 공급하는 시뮬레이션 전용 VisionSource 구현체입니다.
    주요속성:
        mock_mqtt (InMemoryMQTTClient): 가상 파이카 상태 메시지를 주입할 인메모리 MQTT 클라이언트
        timeline (List[Tuple[str, str, Point2D, Sequence[BBox]]]): 프레임별 (차량상태, 통과노드, 차량위치, 장애물목록)
        sim_time (float): 가상 시뮬레이션 누적 시각(초)
        step_dt (float): 프레임 간 가상 시간 간격(초)
        _cursor (int): 현재 재생 중인 타임라인 인덱스
    주요메서드:
        read_inference: 다음 시뮬레이션 스텝의 MQTT 상태 주입 및 비전 패킷 반환
    """

    def __init__(
        self,
        roi_map: ROIMap,
        mock_mqtt: InMemoryMQTTClient,
        start_time: float = 1000.0,
        step_dt: float = 0.2,
    ) -> None:
        """
        함수이름: __init__
        기능: 초기 최적 경로(N1->N2->N3->N4->N8->N12) 주행 중 N3 돌발 차단 발생 ->
              N2 직선 후진 복귀 -> 우회(N2->N6->N7->N8->N12) 완주 타임라인을 구성합니다.
        인자:
            roi_map (ROIMap): 노드 및 섹터 중심 픽셀 좌표를 조회할 ROI 맵 객체
            mock_mqtt (InMemoryMQTTClient): 파이카 상태 보고를 주입할 Mock MQTT 인스턴스
            start_time (float): 초기 가상 타임스탬프 (기본값: 1000.0)
            step_dt (float): 스텝당 경과 시간(초) (기본값: 0.2)
        리턴값:
            None: 반환값 없음
        """
        self.mock_mqtt = mock_mqtt
        self.sim_time = start_time
        self.step_dt = step_dt
        self._cursor = 0

        n3_cx, n3_cy = roi_map.node_rois["N3"].center
        obs_n3 = [_point_to_bbox(n3_cx, n3_cy, 15.0)]

        self.timeline: List[Tuple[str, str, Point2D, Sequence[BBox]]] = [
            ("MOVING", "N1",  roi_map.node_rois["N1"].center, []),
            ("MOVING", "N1",  roi_map.sector_rois["S_N1_N2"].center, []),
            ("MOVING", "N2",  roi_map.node_rois["N2"].center, []),
            ("MOVING", "N2",  roi_map.sector_rois["S_N2_N3"].center, obs_n3),
            ("MOVING", "N2",  roi_map.sector_rois["S_N2_N3"].center, obs_n3),
            ("STOP",   "N2",  roi_map.sector_rois["S_N2_N3"].center, obs_n3),
            ("STOP",   "N2",  roi_map.sector_rois["S_N2_N3"].center, obs_n3),
            ("STOP",   "N2",  roi_map.sector_rois["S_N2_N3"].center, obs_n3),
            ("STOP",   "N2",  roi_map.sector_rois["S_N2_N3"].center, obs_n3),
            ("STOP",   "N2",  roi_map.sector_rois["S_N2_N3"].center, obs_n3),
            ("MOVING", "N2",  roi_map.node_rois["N2"].center, obs_n3),
            ("MOVING", "N2",  roi_map.sector_rois["S_N2_N6"].center, obs_n3),
            ("MOVING", "N6",  roi_map.node_rois["N6"].center, obs_n3),
            ("MOVING", "N6",  roi_map.sector_rois["S_N6_N7"].center, obs_n3),
            ("MOVING", "N7",  roi_map.node_rois["N7"].center, obs_n3),
            ("MOVING", "N7",  roi_map.sector_rois["S_N7_N8"].center, obs_n3),
            ("MOVING", "N8",  roi_map.node_rois["N8"].center, obs_n3),
            ("MOVING", "N8",  roi_map.sector_rois["S_N8_N12"].center, obs_n3),
            ("STOP",   "N12", roi_map.node_rois["N12"].center, obs_n3),
        ]

    def read_inference(self) -> Optional[VisionInferencePacket]:
        """
        함수이름: read_inference
        기능: 타임라인에서 다음 스텝을 꺼내 가상 파이카 MQTT 상태를 주입하고 비전 추론 패킷을 반환합니다.
        인자:
            없음
        리턴값:
            Optional[VisionInferencePacket]: 가상 프레임 추론 패킷 (시나리오 종료 시 None)
        """
        if self._cursor >= len(self.timeline):
            return None

        car_state, mqtt_node, (ax, ay), obs_list = self.timeline[self._cursor]
        self._cursor += 1
        self.sim_time += self.step_dt

        self.mock_mqtt.inject_car_status(
            state=car_state,
            passed_node=mqtt_node,
            timestamp=self.sim_time,
            plan_id=self._latest_plan_id(),
            reports_plan=True,
        )
        return VisionInferencePacket(
            frame=None,
            obstacle_bboxes=obs_list,
            agv_bboxes=[_point_to_bbox(ax, ay, 14.0)],
            timestamp=self.sim_time,
        )


    def _latest_plan_id(self) -> Optional[int]:
        """
        함수이름: _latest_plan_id
        기능: v0.7 파이카를 흉내 내어, 관제가 마지막으로 보낸 계획의 plan_id를 "실행 중 계획"으로 돌려줍니다.
              (모든 계획을 즉시 수락하는 가상 파이카, 마지막이 STOP이면 None)
        인자:
            없음
        리턴값:
            Optional[int]: 마지막 PATH의 plan_id, 마지막 명령이 STOP이거나 송신 이력이 없으면 None
        """
        payloads = self.mock_mqtt.published_payloads
        if not payloads or payloads[-1].get("cmd_type") != "PATH":
            return None
        return payloads[-1].get("plan_id")  # type: ignore[return-value]


def run_demo_simulation(roi_mode: str = "HARDCODED") -> None:
    """
    함수이름: run_demo_simulation
    기능: 실물 카메라와 브로커 없이 main.py의 5단계 관제 파이프라인을 그대로 구동하여
          로그 및 오버레이 녹화 영상을 생성합니다.
    인자:
        roi_mode (str): 시뮬레이션에 적용할 ROI 매핑 방식 ("HARDCODED" 또는 "HOMOGRAPHY")
    리턴값:
        None: 반환값 없음
    """
    from .map_graph import create_roi_provider

    cfg = ControlConfig(
        roi_mode=roi_mode,
        obstacle_on_frames=3,
        obstacle_off_frames=3,
        agv_loc_on_frames=1,
        ring_buffer_size=4,
        status_poll_interval=0.2,
        display_enabled=False,
        record_video=True,
    )
    roi_map = create_roi_provider(cfg).build_roi_map()
    mock_mqtt = InMemoryMQTTClient(cfg)
    sim_source = SimulatedVisionSource(roi_map=roi_map, mock_mqtt=mock_mqtt)

    run_control_pipeline(
        config=cfg,
        vision_source=sim_source,
        mqtt_client=mock_mqtt,
        start_timestamp=sim_source.sim_time,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="AGV 관제 단독 시나리오 데모 시뮬레이터")
    parser.add_argument(
        "--roi-mode",
        choices=["HARDCODED", "HOMOGRAPHY"],
        default="HARDCODED",
        help="시뮬레이션에 사용할 ROI 매핑 방식",
    )
    args = parser.parse_args()
    run_demo_simulation(roi_mode=args.roi_mode)
