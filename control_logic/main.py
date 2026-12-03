"""
모듈이름: main.py
역할: 라즈베리파이4 관제 디바이스의 최상위 실행 진입점으로, 파이카메라 비전 추론 수신부터
      맵 갱신, 링버퍼 감시, FSM 경로 판단·MQTT 하달, 영상 녹화까지의 5단계 아키텍처 흐름을 구동합니다.
주요구성:
    - run_control_pipeline (함수): 5단계 관제 제어 파이프라인 메인 루프
    - main (함수): 설정 로드 및 기본 파이카메라+ONNX 추론 소스(PiCameraONNXVisionSource) 자동 연결 진입점
연동모듈:
    - config.py, qa_logger.py, vision_interface.py, onnx_vision_source.py,
      orchestrator.py, state_machine.py, mqtt_client.py
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
import time
from typing import Optional

# control_logic 폴더 내부에서 `python main.py`로 직접 단독 실행할 때도 상대 임포트가 동작하도록 패키지 부트스트랩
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
from .mqtt_client import BaseControlMQTTClient
from .onnx_vision_source import PiCameraONNXVisionSource
from .orchestrator import ControlOrchestrator
from .qa_logger import setup_qa_logging
from .state_machine import FSMState
from .vision_interface import VisionSource


def run_control_pipeline(
    config: ControlConfig,
    vision_source: VisionSource,
    mqtt_client: Optional[BaseControlMQTTClient] = None,
    start_timestamp: Optional[float] = None,
) -> None:
    """
    함수이름: run_control_pipeline
    기능: 관제 시스템의 전체 5단계 데이터 파이프라인(비전 수신 -> 맵/위치 갱신 -> 링버퍼 감시 ->
          FSM 판단·MQTT 송신 -> 오버레이 녹화)을 목적지 도착 또는 스트림 종료까지 순차 구동합니다.
    인자:
        config (ControlConfig): 관제 하이퍼파라미터 및 환경 설정 객체
        vision_source (VisionSource): 파이카메라 프레임 및 추론 박스를 공급하는 비전 소스 객체
        mqtt_client (Optional[BaseControlMQTTClient]): 외부 주입용 MQTT 클라이언트 (None이면 실물 브로커 연결)
        start_timestamp (Optional[float]): 관제 시작 기준 타임스탬프 (None이면 현재 시각)
    리턴값:
        None: 반환값 없음
    """
    setup_qa_logging(config.log_dir)
    orchestrator = ControlOrchestrator(config=config, mqtt_client=mqtt_client)

    orchestrator.start(now=start_timestamp)
    try:
        while True:
            # [1단계] 파이카메라 영상 프레임 및 객체 탐지(장애물 / 파이카) 추론 결과 수신
            packet = vision_source.read_inference()
            if packet is None:
                break
            ts = time.time() if packet.timestamp is None else float(packet.timestamp)

            # [2단계] 맵 장애물 연속 프레임 디바운싱, 비전 차량 위치 우선 갱신 및 MQTT 크로스체크 동기화
            map_changed = orchestrator.graph.update_vision(
                obstacle_bboxes=packet.obstacle_bboxes,
                agv_bboxes=packet.agv_bboxes,
            )
            orchestrator.sync_pending_mqtt()

            # [3단계] 링버퍼 상태·통신 감시 갱신 주기 도래 여부 확인
            poll_due = orchestrator.check_poll_due(ts)

            # [4단계] BFS 경로 탐색, FSM 상태 전이 판단 및 파이카 MQTT 명령 자동 하달
            step_out = orchestrator.fsm.step(
                map_changed=map_changed,
                poll_ring_buffer=poll_due,
                now=ts,
            )

            # [5단계] 탑뷰 디버그 오버레이 합성 및 주행 영상 자동 녹화
            orchestrator.visualizer.render_and_record(
                frame=packet.frame,
                fsm_state=step_out.curr_state,
                pose=step_out.pose,
                ring_snapshot=step_out.ring_snapshot,
                active_plan=orchestrator.fsm.last_dispatched_plan,
                planned_remaining_nodes=orchestrator.fsm.active_plan_nodes,
                obstacle_bboxes=packet.obstacle_bboxes,
                agv_bboxes=packet.agv_bboxes,
            )

            if step_out.curr_state == FSMState.ARRIVED:
                break
    finally:
        close_vision = getattr(vision_source, "close", None)
        if callable(close_vision):
            close_vision()
        orchestrator.shutdown()


def main(vision_source: Optional[VisionSource] = None) -> None:
    """
    함수이름: main
    기능: 기본 관제 설정(ControlConfig)을 로드하고 파이카메라+ONNX 추론 모듈(PiCameraONNXVisionSource)을
          자동 연결하여 5단계 관제 파이프라인을 시작합니다.
    인자:
        vision_source (Optional[VisionSource]): 외부 커스텀 비전 소스 (None이면 PiCameraONNXVisionSource 기본 생성)
    리턴값:
        None: 반환값 없음
    """
    config = ControlConfig()
    active_source = (
        vision_source
        if vision_source is not None
        else PiCameraONNXVisionSource(config=config)
    )
    run_control_pipeline(config=config, vision_source=active_source)


if __name__ == "__main__":
    main()
