"""
모듈이름: mqtt_client.py
역할: 관제 디바이스와 파이카 간 QoS 1 MQTT 양방향 통신(명령 하달 송신 및 상태/노드 수신)을
      스레드 안전하게 처리하며, 오프라인 QA 시뮬레이션을 위한 인메모리 Mock 클라이언트를 함께 제공합니다.
주요구성:
    - CarStatusMessage (데이터클래스): 파이카로부터 수신된 상태 및 통과 노드 보고 구조체
    - parse_last_reject (함수): v0.7 상태 메시지의 last_reject 필드 정규화
    - BaseControlMQTTClient (기반클래스): 실물 MQTT와 Mock 클라이언트의 공통 추상 인터페이스
    - PahoControlMQTTClient (클래스): paho-mqtt 기반 실제 Mosquitto 브로커 연동 클라이언트
    - InMemoryMQTTClient (클래스): 브로커 없이 로컬 시뮬레이션 및 단위 테스트를 지원하는 Mock 클라이언트
연동모듈:
    - config.py (브로커 주소/포트/토픽/QoS 설정 참조)
    - path_planner.py (PathPlan 직렬화 송신)
    - main.py (ControlOrchestrator에서 생성 및 콜백 연결)
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import logging
import threading
import time
from typing import Callable, Deque, Dict, List, Optional

from .config import ControlConfig
from .path_planner import PathPlan

logger = logging.getLogger(__name__)

try:
    import paho.mqtt.client as paho_mqtt  # type: ignore

    _HAS_PAHO = True
except ImportError:
    paho_mqtt = None
    _HAS_PAHO = False


@dataclass(frozen=True)
class CarStatusMessage:
    """
    클래스이름: CarStatusMessage
    기능: 파이카가 주기적으로 발행하는 상태 토픽(agv/car/status)의 파싱 결과를 담는 불변 데이터클래스입니다.
    주요속성:
        state (str): 파이카 현재 주행 상태 ("MOVING" | "STOP")
        passed_node (Optional[str]): 마지막으로 감지한 교차로 노드 ID (위치 추론 및 크로스체크용, 없으면 None)
        timestamp (float): 파이카 측 송신 UNIX 타임스탬프
        received_at (float): 관제 디바이스가 메시지를 수신한 시각
        node_seq (Optional[int]): 교차로 감지 시마다 1씩 증가하는 선택적 시퀀스 번호 (동일 노드 후진 재방문 즉시 구분용)
        plan_id (Optional[int]): 파이카가 지금 실행 중인 계획 번호 (v0.7, STOP 뒤·출발 전에는 None)
        last_reject (Optional[Dict[str, object]]): 마지막으로 거부한 계획 {"plan_id", "reason"} (v0.7, 없으면 None)
        reports_plan (bool): 상태 메시지에 plan_id 필드가 실려 왔는지 (True면 v0.7 파이카로 보고 계획 확인 수행)
    """

    state: str
    passed_node: Optional[str]
    timestamp: float
    received_at: float
    node_seq: Optional[int] = None
    plan_id: Optional[int] = None
    last_reject: Optional[Dict[str, object]] = None
    reports_plan: bool = False


def parse_last_reject(raw: object) -> Optional[Dict[str, object]]:
    """
    함수이름: parse_last_reject
    기능: 상태 메시지의 last_reject 필드를 {"plan_id": int|None, "reason": str} 형태로 정규화합니다.
    인자:
        raw (object): 수신한 last_reject 값 (dict 또는 None)
    리턴값:
        Optional[Dict[str, object]]: 정규화된 거부 정보, 형식이 맞지 않거나 없으면 None
    """
    if not isinstance(raw, dict):
        return None
    pid = raw.get("plan_id")
    return {
        "plan_id": None if pid is None else int(pid),
        "reason": str(raw.get("reason", "")),
    }


class BaseControlMQTTClient:
    """
    클래스이름: BaseControlMQTTClient
    기능: 실물 브로커 클라이언트(PahoControlMQTTClient)와 테스트용 Mock 클라이언트(InMemoryMQTTClient)가
          동일한 메서드 시그니처로 동작하도록 규정한 공통 기반 클래스입니다.
    주요속성:
        없음 (하위 구현체에서 정의)
    주요메서드:
        start / stop: 통신 루프 기동 및 종료
        publish_plan: PathPlan 명령 페이로드 발행
        drain_status_messages: 적재된 차량 상태 메시지 일괄 인출
    """

    def start(self) -> None:
        """
        함수이름: start
        기능: MQTT 브로커 연결 및 백그라운드 메시지 수신 루프를 시작합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        raise NotImplementedError

    def stop(self) -> None:
        """
        함수이름: stop
        기능: 백그라운드 수신 루프를 중지하고 MQTT 브로커 연결을 종료합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        raise NotImplementedError

    def publish_plan(
        self, plan: PathPlan, timestamp: Optional[float] = None
    ) -> Dict[str, object]:
        """
        함수이름: publish_plan
        기능: PathPlan 객체를 JSON으로 직렬화하여 파이카 명령 토픽(agv/control/cmd)으로 발행합니다.
        인자:
            plan (PathPlan): 발행할 경로 또는 정지 계획 객체
            timestamp (Optional[float]): 페이로드에 기록할 타임스탬프 (None이면 현재 시각)
        리턴값:
            Dict[str, object]: 직렬화되어 송신된 JSON 페이로드 딕셔너리
        """
        raise NotImplementedError

    def drain_status_messages(self) -> List[CarStatusMessage]:
        """
        함수이름: drain_status_messages
        기능: 수신 큐에 쌓여 있는 모든 CarStatusMessage 목록을 꺼내고 큐를 비웁니다.
        인자:
            없음
        리턴값:
            List[CarStatusMessage]: 수신된 차량 상태 메시지 리스트
        """
        raise NotImplementedError


class PahoControlMQTTClient(BaseControlMQTTClient):
    """
    클래스이름: PahoControlMQTTClient
    기능: paho-mqtt 라이브러리를 사용하여 실제 Mosquitto 브로커와 QoS 1로 통신하며,
          백그라운드 콜백 스레드와 메인 제어 스레드 간 데이터를 Lock으로 안전하게 공유하는 클래스입니다.
    주요속성:
        config (ControlConfig): 브로커 접속 및 토픽 설정 객체
        _on_status_callback (Optional[Callable]): 상태 메시지 수신 즉시 호출할 콜백 함수
        _rx_queue (Deque[CarStatusMessage]): 수신된 상태 메시지 임시 버퍼 큐
        _lock (threading.Lock): 수신 큐 스레드 동기화 락
        _client (object): 내부 paho.mqtt.client.Client 인스턴스
    주요메서드:
        start / stop: 브로커 접속 및 loop_start/loop_stop 제어
        publish_plan: 파이카 제어 명령 JSON 직렬화 및 발행
        drain_status_messages: 스레드 안전 수신 메시지 인출
    """

    def __init__(
        self,
        config: ControlConfig,
        on_status_callback: Optional[Callable[[CarStatusMessage], None]] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: paho-mqtt 기반 관제 클라이언트를 생성하고 연결/메시지 수신 콜백과 동기화 락을 설정합니다.
        인자:
            config (ControlConfig): 브로커 호스트, 포트, QoS, 토픽 정보가 담긴 설정 객체
            on_status_callback (Optional[Callable[[CarStatusMessage], None]]): 상태 수신 시 즉시 호출할 콜백 함수
        리턴값:
            None: 반환값 없음
        """
        if not _HAS_PAHO:
            raise RuntimeError(
                "paho-mqtt 패키지가 설치되어 있지 않습니다. `pip install paho-mqtt` 후 실행하거나 mock 모드를 사용하세요."
            )
        self.config = config
        self._on_status_callback = on_status_callback
        self._rx_queue: Deque[CarStatusMessage] = deque(maxlen=256)
        self._lock = threading.Lock()

        if hasattr(paho_mqtt, "CallbackAPIVersion"):
            self._client = paho_mqtt.Client(
                paho_mqtt.CallbackAPIVersion.VERSION2,
                client_id="agv_control_device",
            )
        else:
            self._client = paho_mqtt.Client(client_id="agv_control_device")

        self._client.on_connect = self._on_connect
        self._client.on_message = self._on_message
        self._client.on_disconnect = self._on_disconnect

    def _on_connect(self, client: object, _userdata: object, *_args: object) -> None:
        """
        함수이름: _on_connect
        기능: 브로커 연결 성공 시 호출되어 파이카 상태 보고 토픽(agv/car/status)을 QoS 1로 구독합니다.
        인자:
            client (object): paho-mqtt 클라이언트 인스턴스
            _userdata (object): 사용자 데이터 (미사용)
            *_args (object): paho 버전별 추가 연결 결과 인자
        리턴값:
            None: 반환값 없음
        """
        logger.info(
            "[MQTT] Connected to broker %s:%d (QoS=%d)",
            self.config.mqtt_broker_host,
            self.config.mqtt_broker_port,
            self.config.mqtt_qos,
        )
        client.subscribe(self.config.topic_car_status, qos=self.config.mqtt_qos)  # type: ignore[attr-defined]

    def _on_disconnect(self, *_args: object) -> None:
        """
        함수이름: _on_disconnect
        기능: 브로커와의 연결이 해제되었을 때 경고 로그를 기록합니다.
        인자:
            *_args (object): paho 버전별 연결 해제 인자
        리턴값:
            None: 반환값 없음
        """
        logger.warning("[MQTT] Disconnected from broker")

    def _on_message(self, _client: object, _userdata: object, msg: object) -> None:
        """
        함수이름: _on_message
        기능: 파이카 상태 메시지 수신 시 JSON을 파싱하여 스레드 안전 수신 큐에 적재하고 콜백을 호출합니다.
        인자:
            _client (object): paho-mqtt 클라이언트 인스턴스
            _userdata (object): 사용자 데이터 (미사용)
            msg (object): 수신된 MQTTMessage 객체 (payload 바이트 포함)
        리턴값:
            None: 반환값 없음
        """
        rx_ts = time.time()
        try:
            raw_text = msg.payload.decode("utf-8")  # type: ignore[attr-defined]
            data = json.loads(raw_text)
            car_state = str(data["state"]).strip().upper()
            passed_raw = data.get("passed_node")
            passed_node = None if passed_raw in (None, "") else str(passed_raw).strip().upper()
            seq_raw = data.get("node_seq")
            node_seq = None if seq_raw is None else int(seq_raw)
            msg_ts = float(data.get("timestamp", rx_ts))
            plan_raw = data.get("plan_id")
            parsed = CarStatusMessage(
                state=car_state,
                passed_node=passed_node,
                timestamp=msg_ts,
                received_at=rx_ts,
                node_seq=node_seq,
                plan_id=None if plan_raw is None else int(plan_raw),
                last_reject=parse_last_reject(data.get("last_reject")),
                reports_plan="plan_id" in data,
            )
        except Exception as exc:
            logger.error("[MQTT RX ERROR] 잘못된 상태 페이로드 무시: %s", exc)
            return

        logger.debug(
            "[MQTT RX] topic=%s state=%s passed_node=%s node_seq=%s plan_id=%s last_reject=%s ts=%.3f",
            self.config.topic_car_status,
            parsed.state,
            parsed.passed_node,
            parsed.node_seq,
            parsed.plan_id,
            parsed.last_reject,
            parsed.timestamp,
        )
        with self._lock:
            self._rx_queue.append(parsed)

        if self._on_status_callback is not None:
            self._on_status_callback(parsed)

    def start(self) -> None:
        """
        함수이름: start
        기능: 설정된 Mosquitto 브로커에 접속하고 비동기 네트워크 루프 스레드(loop_start)를 기동합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self._client.connect(
            self.config.mqtt_broker_host,
            self.config.mqtt_broker_port,
            keepalive=self.config.mqtt_keepalive,
        )
        self._client.loop_start()

    def stop(self) -> None:
        """
        함수이름: stop
        기능: 비동기 네트워크 루프 스레드를 정지하고 브로커 연결을 정상 종료합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self._client.loop_stop()
        self._client.disconnect()

    def publish_plan(
        self, plan: PathPlan, timestamp: Optional[float] = None
    ) -> Dict[str, object]:
        """
        함수이름: publish_plan
        기능: PathPlan을 JSON 문자열로 직렬화하여 설정된 QoS(기본 1)로 명령 토픽에 발행합니다.
        인자:
            plan (PathPlan): 송신할 주행 경로 또는 정지 계획 객체
            timestamp (Optional[float]): 명령 생성 타임스탬프 (None이면 현재 시각 사용)
        리턴값:
            Dict[str, object]: 발행된 JSON 페이로드 딕셔너리
        """
        ts = time.time() if timestamp is None else float(timestamp)
        payload = plan.to_payload_dict(ts)
        encoded = json.dumps(payload, ensure_ascii=False)
        info = self._client.publish(
            self.config.topic_control_cmd,
            payload=encoded,
            qos=self.config.mqtt_qos,
        )
        logger.info(
            "[MQTT TX] topic=%s payload=%s (rc=%s)",
            self.config.topic_control_cmd,
            encoded,
            getattr(info, "rc", "unknown"),
        )
        return payload

    def drain_status_messages(self) -> List[CarStatusMessage]:
        """
        함수이름: drain_status_messages
        기능: 락으로 보호된 내부 수신 큐에서 적재된 차량 상태 메시지 전체를 반환하고 큐를 비웁니다.
        인자:
            없음
        리턴값:
            List[CarStatusMessage]: 수신된 차량 상태 메시지 목록
        """
        with self._lock:
            items = list(self._rx_queue)
            self._rx_queue.clear()
            return items


class InMemoryMQTTClient(BaseControlMQTTClient):
    """
    클래스이름: InMemoryMQTTClient
    기능: 외부 Mosquitto 브로커 없이 메모리 상에서 송신 명령을 수집하고 가상 파이카 상태를 주입할 수 있는
          스레드 안전 테스트/시뮬레이션 전용 MQTT 클라이언트 클래스입니다.
    주요속성:
        config (ControlConfig): 관제 설정 객체
        published_payloads (List[Dict[str, object]]): 관제가 발행한 모든 명령 페이로드 기록 리스트
        started (bool): 클라이언트 시작 상태 플래그
        _rx_queue (Deque[CarStatusMessage]): 주입된 가상 파이카 상태 메시지 큐
        _lock (threading.Lock): 스레드 동기화 락
    주요메서드:
        publish_plan: 발행 페이로드 메모리 기록
        inject_car_status: 외부 시뮬레이터에서 파이카 상태 메시지 주입
        drain_status_messages: 적재된 상태 메시지 인출
    """

    def __init__(
        self,
        config: ControlConfig,
        on_status_callback: Optional[Callable[[CarStatusMessage], None]] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: 외부 브로커 없이 메모리 내에서 송수신 내역을 기록·주입할 수 있는 Mock 클라이언트를 초기화합니다.
        인자:
            config (ControlConfig): 관제 설정 객체
            on_status_callback (Optional[Callable[[CarStatusMessage], None]]): 상태 주입 시 호출할 콜백 함수
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self._on_status_callback = on_status_callback
        self._rx_queue: Deque[CarStatusMessage] = deque(maxlen=256)
        self.published_payloads: List[Dict[str, object]] = []
        self._lock = threading.Lock()
        self.started: bool = False

    def start(self) -> None:
        """
        함수이름: start
        기능: 인메모리 Mock MQTT 클라이언트를 활성 상태로 전환합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.started = True
        logger.info("[MQTT-MOCK] In-memory MQTT client started")

    def stop(self) -> None:
        """
        함수이름: stop
        기능: 인메모리 Mock MQTT 클라이언트를 비활성 상태로 종료합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.started = False
        logger.info("[MQTT-MOCK] In-memory MQTT client stopped")

    def publish_plan(
        self, plan: PathPlan, timestamp: Optional[float] = None
    ) -> Dict[str, object]:
        """
        함수이름: publish_plan
        기능: PathPlan 페이로드를 published_payloads 리스트에 스레드 안전하게 기록하고 로그를 남깁니다.
        인자:
            plan (PathPlan): 발행할 경로 또는 정지 계획 객체
            timestamp (Optional[float]): 명령 타임스탬프 (None이면 현재 시각)
        리턴값:
            Dict[str, object]: 기록된 페이로드 딕셔너리
        """
        ts = time.time() if timestamp is None else float(timestamp)
        payload = plan.to_payload_dict(ts)
        with self._lock:
            self.published_payloads.append(payload)
        logger.info(
            "[MQTT-MOCK TX] topic=%s payload=%s",
            self.config.topic_control_cmd,
            json.dumps(payload, ensure_ascii=False),
        )
        return payload

    def inject_car_status(
        self,
        state: str,
        passed_node: Optional[str] = None,
        timestamp: Optional[float] = None,
        node_seq: Optional[int] = None,
        plan_id: Optional[int] = None,
        last_reject: Optional[Dict[str, object]] = None,
        reports_plan: Optional[bool] = None,
    ) -> CarStatusMessage:
        """
        함수이름: inject_car_status
        기능: 가상 파이카 또는 테스트 코드에서 상태 보고 메시지(MOVING/STOP, passed_node, node_seq,
              v0.7 plan_id / last_reject)를 관제에 주입합니다.
        인자:
            state (str): 가상 파이카 주행 상태 ("MOVING" | "STOP")
            passed_node (Optional[str]): 최근 감지한 교차로 노드 ID (없으면 None)
            timestamp (Optional[float]): 수신 기준 타임스탬프 (None이면 현재 시각)
            node_seq (Optional[int]): 교차로 통과 이벤트 시퀀스 번호 (선택값)
            plan_id (Optional[int]): 가상 파이카가 실행 중인 계획 번호 (v0.7)
            last_reject (Optional[Dict[str, object]]): 마지막 거부 {"plan_id", "reason"} (v0.7)
            reports_plan (Optional[bool]): plan_id 필드 포함 여부 (None이면 plan_id/last_reject 중 하나라도 있으면 True)
        리턴값:
            CarStatusMessage: 생성되어 주입된 상태 메시지 객체
        """
        now = time.time() if timestamp is None else float(timestamp)
        msg = CarStatusMessage(
            state=state.strip().upper(),
            passed_node=None if passed_node is None else passed_node.strip().upper(),
            timestamp=now,
            received_at=now,
            node_seq=node_seq,
            plan_id=plan_id,
            last_reject=parse_last_reject(last_reject),
            reports_plan=(
                (plan_id is not None or last_reject is not None)
                if reports_plan is None
                else bool(reports_plan)
            ),
        )
        with self._lock:
            self._rx_queue.append(msg)
        if self._on_status_callback is not None:
            self._on_status_callback(msg)
        return msg

    def drain_status_messages(self) -> List[CarStatusMessage]:
        """
        함수이름: drain_status_messages
        기능: Mock 수신 큐에 적재된 모든 상태 메시지를 꺼내 리스트로 반환하고 큐를 비웁니다.
        인자:
            없음
        리턴값:
            List[CarStatusMessage]: 적재되어 있던 상태 메시지 목록
        """
        with self._lock:
            items = list(self._rx_queue)
            self._rx_queue.clear()
            return items
