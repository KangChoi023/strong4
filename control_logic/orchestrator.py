"""
모듈이름: orchestrator.py
역할: 맵 그래프, 경로 탐색기, 링버퍼, 상태 머신(FSM), MQTT 클라이언트, 시각화 녹화기 인스턴스를 생성하고
      송수신 콜백 및 스텝 실행 헬퍼를 관리하는 통합 조립 모듈입니다.
주요구성:
    - ControlOrchestrator (클래스): 관제 하위 모듈 조립, 콜백 바인딩 및 생명주기(시작/프레임처리/종료) 관리기
연동모듈:
    - config.py, vision_interface.py, map_graph.py, path_planner.py, ring_buffer.py,
      state_machine.py, mqtt_client.py, visualizer.py, plan_tracker.py (MQTT 규약 v0.7 계획 확인)
"""

from __future__ import annotations

import time
from typing import Optional

from .config import ControlConfig
from .map_graph import MapGraph
from .mqtt_client import (
    BaseControlMQTTClient,
    CarStatusMessage,
    InMemoryMQTTClient,
    PahoControlMQTTClient,
)
from .path_planner import PathPlan, PathPlanner
from .plan_tracker import PlanConfirmTracker
from .ring_buffer import StatusRingBuffer
from .state_machine import ControlStateMachine, StepOutput
from .vision_interface import VisionInferencePacket
from .visualizer import ControlVisualizer


class ControlOrchestrator:
    """
    클래스이름: ControlOrchestrator
    기능: 비전 추론 입력, 3x4 맵 그래프, 상태 감시 링버퍼, 제어 상태 머신(FSM), MQTT 통신 클라이언트,
          오버레이 녹화기를 하나로 조립하고 상호 콜백을 연결하는 통합 관제 컨텍스트 클래스입니다.
    주요속성:
        config (ControlConfig): 전체 관제 설정 객체
        graph (MapGraph): 3x4 맵 장애물 및 비전 차량 위치 추적기
        planner (PathPlanner): BFS 최단 경로 및 통합 명령 변환기
        ring_buffer (StatusRingBuffer): 정지 포화 및 통신 감시 링버퍼
        plan_tracker (PlanConfirmTracker): v0.7 plan_id 발급 및 계획 적용·거부·유실 확인기 (FSM과 공유)
        mqtt (BaseControlMQTTClient): 실제 브로커 또는 Mock MQTT 통신 클라이언트
        fsm (ControlStateMachine): 6단계 관제 제어 상태 머신
        visualizer (ControlVisualizer): 디버그 오버레이 및 자동 영상 녹화기
    주요메서드:
        start / shutdown: 관제 개시(초기 경로 발행) 및 자원 안전 종료
        sync_pending_mqtt / check_poll_due: 수신 큐 동기화 및 링버퍼 폴링 주기 도래 확인
        process_vision_frame: 단일 비전 프레임 추론 패킷 일괄 처리
    """

    def __init__(
        self,
        config: Optional[ControlConfig] = None,
        mqtt_client: Optional[BaseControlMQTTClient] = None,
        use_mock_mqtt: bool = False,
    ) -> None:
        """
        함수이름: __init__
        기능: 맵 그래프, 경로 탐색기, 상태 감시 링버퍼, MQTT 클라이언트, FSM, 녹화 시각화기를 통합 생성합니다.
        인자:
            config (Optional[ControlConfig]): 관제 설정 객체 (None이면 기본 설정 사용)
            mqtt_client (Optional[BaseControlMQTTClient]): 외부 주입용 MQTT 클라이언트 인스턴스
            use_mock_mqtt (bool): True이면 브로커 없이 동작하는 InMemoryMQTTClient를 자동 생성
        리턴값:
            None: 반환값 없음
        """
        self.config = config or ControlConfig()
        self.config.validate()

        self.graph = MapGraph(self.config)
        self.planner = PathPlanner(self.graph)
        self.ring_buffer = StatusRingBuffer(
            size=self.config.ring_buffer_size,
            comm_timeout=self.config.comm_timeout,
        )
        self.plan_tracker = PlanConfirmTracker(
            ack_timeout=self.config.plan_ack_timeout,
            max_failures=self.config.plan_max_failures,
            confirm_enabled=self.config.plan_confirm_enabled,
        )

        if mqtt_client is not None:
            self.mqtt = mqtt_client
        elif use_mock_mqtt:
            self.mqtt = InMemoryMQTTClient(
                self.config, on_status_callback=self._on_car_status_rx
            )
        else:
            self.mqtt = PahoControlMQTTClient(
                self.config, on_status_callback=self._on_car_status_rx
            )

        self.fsm = ControlStateMachine(
            config=self.config,
            graph=self.graph,
            planner=self.planner,
            ring_buffer=self.ring_buffer,
            on_dispatch=self._on_plan_dispatch,
            plan_tracker=self.plan_tracker,
        )
        self.visualizer = ControlVisualizer(self.config, self.graph)
        self._last_poll_ts: Optional[float] = None

    def _on_plan_dispatch(self, plan: PathPlan, timestamp: float) -> None:
        """
        함수이름: _on_plan_dispatch
        기능: FSM에서 결정된 경로/정지 계획을 MQTT 클라이언트를 통해 파이카로 송신합니다.
        인자:
            plan (PathPlan): 송신할 주행 또는 정지 계획 객체
            timestamp (float): 송신 타임스탬프
        리턴값:
            None: 반환값 없음
        """
        self.mqtt.publish_plan(plan, timestamp=timestamp)

    def _on_car_status_rx(self, msg: CarStatusMessage) -> None:
        """
        함수이름: _on_car_status_rx
        기능: 파이카로부터 상태 메시지 수신 시 링버퍼에 상태를 기록하고, v0.7 계획 확인기에 최신 상태를 넘긴 뒤
              비전 크로스체크 또는 MQTT 위치 추론을 수행합니다. 계획 확인기 lock 안에서 처리하여
              FSM의 거부·유실 되돌리기와 섞이지 않게 합니다.
        인자:
            msg (CarStatusMessage): 수신된 파이카 상태 및 통과 노드 메시지 객체
        리턴값:
            None: 반환값 없음
        """
        self.ring_buffer.record_rx(msg.state, now=msg.received_at)
        with self.plan_tracker.lock:
            self.plan_tracker.on_status(msg)
            self.graph.crosscheck_mqtt_node(
                msg.passed_node, car_state=msg.state, node_seq=msg.node_seq
            )

    def sync_pending_mqtt(self) -> None:
        """
        함수이름: sync_pending_mqtt
        기능: 외부 주입된 MQTT 수신 큐에 미처리 상태 메시지가 남아 있을 경우 이를 인출하여 반영합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        for msg in self.mqtt.drain_status_messages():
            if getattr(self.mqtt, "_on_status_callback", None) is None:
                self._on_car_status_rx(msg)

    def check_poll_due(self, timestamp: float) -> bool:
        """
        함수이름: check_poll_due
        기능: 마지막 링버퍼 폴링 시각으로부터 STATUS_POLL_INTERVAL 주기가 도래했는지 판별하고 시각을 갱신합니다.
        인자:
            timestamp (float): 현재 프레임 기준 타임스탬프
        리턴값:
            bool: 이번 프레임에서 링버퍼 tick() 갱신을 수행해야 하면 True, 아니면 False
        """
        should_poll = (
            self._last_poll_ts is None
            or (timestamp - self._last_poll_ts) >= self.config.status_poll_interval - 1e-6
        )
        if should_poll:
            self._last_poll_ts = timestamp
        return should_poll

    def start(self, now: Optional[float] = None) -> StepOutput:
        """
        함수이름: start
        기능: MQTT 통신을 시작하고 출발지 기준 초기 최적 경로를 계산·발행하여 관제를 개시합니다.
        인자:
            now (Optional[float]): 시작 기준 시각 타임스탬프 (None이면 현재 시각)
        리턴값:
            StepOutput: 초기 출발 명령 및 FSM 전이 결과 객체
        """
        self.mqtt.start()
        ts = time.time() if now is None else float(now)
        self._last_poll_ts = ts
        return self.fsm.start(now=ts)

    def process_vision_frame(self, packet: VisionInferencePacket) -> StepOutput:
        """
        함수이름: process_vision_frame
        기능: 단일 카메라 프레임의 비전 추론 결과를 받아 맵/위치 갱신, 링버퍼 폴링, FSM 판단,
              오버레이 녹화까지 1사이클을 일괄 실행합니다.
        인자:
            packet (VisionInferencePacket): 프레임 이미지 및 장애물/파이카 바운딩 박스가 담긴 패킷
        리턴값:
            StepOutput: 해당 프레임 처리 후의 FSM 상태 및 명령 발행 결과 객체
        """
        ts = time.time() if packet.timestamp is None else float(packet.timestamp)

        map_changed = self.graph.update_vision(
            obstacle_bboxes=packet.obstacle_bboxes,
            agv_bboxes=packet.agv_bboxes,
        )
        self.sync_pending_mqtt()
        poll_due = self.check_poll_due(ts)
        out = self.fsm.step(
            map_changed=map_changed,
            poll_ring_buffer=poll_due,
            now=ts,
        )
        self.visualizer.render_and_record(
            frame=packet.frame,
            fsm_state=out.curr_state,
            pose=out.pose,
            ring_snapshot=out.ring_snapshot,
            active_plan=self.fsm.last_dispatched_plan,
            planned_remaining_nodes=self.fsm.active_plan_nodes,
            obstacle_bboxes=packet.obstacle_bboxes,
            agv_bboxes=packet.agv_bboxes,
        )
        return out

    def shutdown(self) -> None:
        """
        함수이름: shutdown
        기능: 영상 녹화기 및 MQTT 클라이언트를 안전하게 종료합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.visualizer.close()
        self.mqtt.stop()
