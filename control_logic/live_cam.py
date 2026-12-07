"""
모듈이름: live_cam.py
역할: 관제 보드에서 상시 실행하는 비전 감시 프로세스입니다. 천장 파이카메라 + ONNX 추론을 돌려
      8000번 포트 웹 화면(장애물 박스, 차단 노드·섹터 적색 표시)을 계속 송출하고,
      관제 메인(main.py)이 접속하면 탐지 결과를 보내고 메인의 FSM 상태·최적 경로(녹색)를 받아 함께 그립니다.
      메인을 멈추거나 재시작해도 카메라와 웹 화면은 끊기지 않습니다.
      주행 녹화(mp4, RECORD_VIDEO)는 메인이 접속해 상태를 보내는 동안만 기록하여 주행 단위로 파일을 나눕니다.
주요구성:
    - OVERLAY_STALE_SEC (상수): 메인 상태가 이 시간 넘게 안 오면 메인 없음으로 간주
    - run_vision_service (함수): 비전 소스 -> 메인 송신 -> 차단 디바운싱 -> 오버레이 웹 송출/녹화 루프
    - main (함수): 실제 파이카메라 + ONNX 소스로 서비스 시작 (Ctrl+C 종료)
연동모듈:
    - config.py, map_graph.py, onnx_vision_source.py, visualizer.py, vision_link.py, qa_logger.py

실행 (control_logic 폴더에서, 메인보다 먼저):
    python live_cam.py     # 상시 감시 + 웹 http://<관제보드_IP>:8000
    python main.py               # 관제 로직 (언제든 껐다 켜도 됨)
"""

from __future__ import annotations

import dataclasses
import importlib.util
import logging
from pathlib import Path
import sys
from typing import Optional

# control_logic 폴더 내부에서 `python live_cam.py`로 직접 실행할 때도 상대 임포트가 동작하도록 패키지 부트스트랩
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
from .map_graph import MapGraph
from .onnx_vision_source import PiCameraONNXVisionSource
from .qa_logger import setup_qa_logging
from .ring_buffer import RingBufferSnapshot
from .state_machine import FSMState
from .vision_interface import VisionSource
from .vision_link import VisionLinkServer, parse_overlay_state
from .visualizer import ControlVisualizer

logger = logging.getLogger(__name__)

OVERLAY_STALE_SEC: float = 2.0


def run_vision_service(
    config: ControlConfig,
    vision_source: VisionSource,
    server: VisionLinkServer,
    max_frames: Optional[int] = None,
) -> None:
    """
    함수이름: run_vision_service
    기능: 비전 소스가 끝나거나 max_frames에 도달할 때까지 다음을 반복합니다.
          1) 프레임·탐지 결과 수신  2) 메인에 탐지 결과 송신  3) 화면용 차단 노드·섹터 디바운싱
          4) 메인 상태(있으면) 반영해 오버레이 합성, 웹 송출, 메인 접속 중에만 녹화
    인자:
        config (ControlConfig): 관제 설정 (웹·녹화·화면 표시 설정 사용)
        vision_source (VisionSource): 카메라 + ONNX 추론 소스
        server (VisionLinkServer): 메인 연결용 로컬 소켓 서버
        max_frames (Optional[int]): 테스트용 최대 처리 프레임 수 (None이면 무제한)
    리턴값:
        None: 반환값 없음
    """
    graph = MapGraph(config)
    record_wanted = bool(config.record_video)
    visualizer = ControlVisualizer(dataclasses.replace(config, record_video=False), graph)
    idle_ring = RingBufferSnapshot(
        buffer=(), capacity=config.ring_buffer_size, is_disconnected=False,
        reconnected_just_now=False, is_stop_saturated=False,
        last_rx_state=None, seconds_since_rx=None,
    )
    server.start()
    frames = 0
    try:
        while max_frames is None or frames < max_frames:
            packet = vision_source.read_inference()
            if packet is None:
                break
            frames += 1
            server.publish(packet)
            graph.update_vision(
                obstacle_bboxes=packet.obstacle_bboxes,
                agv_bboxes=packet.agv_bboxes,
            )
            overlay = server.latest_overlay(OVERLAY_STALE_SEC)
            if overlay is not None:
                fsm_state, pose, ring, planned = parse_overlay_state(overlay)
                if record_wanted and not visualizer.is_recording:
                    visualizer.start_recording()
            else:
                fsm_state, pose, ring, planned = FSMState.IDLE, graph.get_pose(), idle_ring, []
                if visualizer.is_recording:
                    visualizer.stop_recording()
            visualizer.render_and_record(
                frame=packet.frame,
                fsm_state=fsm_state,
                pose=pose,
                ring_snapshot=ring,
                active_plan=None,
                planned_remaining_nodes=planned,
                obstacle_bboxes=packet.obstacle_bboxes,
                agv_bboxes=packet.agv_bboxes,
            )
    finally:
        close_source = getattr(vision_source, "close", None)
        if callable(close_source):
            close_source()
        server.stop()
        visualizer.close()


def main() -> None:
    """
    함수이름: main
    기능: 기본 설정과 파이카메라+ONNX 추론 소스로 비전 감시 서비스를 시작합니다 (Ctrl+C로 종료).
    인자:
        없음
    리턴값:
        None: 반환값 없음
    """
    config = ControlConfig()
    setup_qa_logging(config.log_dir)
    try:
        run_vision_service(config, PiCameraONNXVisionSource(config=config), VisionLinkServer())
    except KeyboardInterrupt:
        logger.info("[VISION-SERVICE] 종료")


if __name__ == "__main__":
    main()
