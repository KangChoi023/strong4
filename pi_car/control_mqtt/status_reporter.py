"""
모듈이름: status_reporter
역할:
    파이카 상태를 관제 디바이스로 보낸다 (MQTT agv/car/status, QoS 1).
    {"state": "MOVING"|"STOP", "passed_node": "N3"|null, "node_seq": 1,
     "plan_id": 1764700001|null, "last_reject": {"plan_id", "reason"}|null, "timestamp": ...}
    - passed_node / node_seq : cmd_receiver.snapshot()의 current_node / node_seq
                               (교차로에서 pop_next()로 "지금 막 도착한 노드",
                                리스트가 빈 채로 도착하면 passed_node는 null)
    - plan_id / last_reject  : cmd_receiver.snapshot()의 실행 중 계획 번호 / 마지막 거부 (항목 5)
    - state                  : 주행 모듈이 알려 주는 값 (car.py 상태 이름도 받아서 변환)
    - 보내는 시점            : 주기(REPORT_INTERVAL)마다 + 노드·state·plan_id·last_reject가
                               바뀌면 즉시
                               (감시 간격 안에 교차로를 2개 이상 지나 node_seq가 뛰면
                                빠진 노드를 이력에서 꺼내 순서대로 먼저 보낸다, 최대 5개)
    브로커에 연결이 안 돼 있으면 보내지 않는다 (재접속 후 오래된 상태가 몰려가지 않게).
주요구성:
    - [상수구역]        : 토픽, QoS, 보고 주기, state 변환표
    - to_report_state() : car.py 상태 이름 -> "MOVING"/"STOP"
    - build_status()    : snapshot + state -> 보낼 dict (순수 함수)
    - status_key()      : 보낸 dict -> "바뀌었나" 비교용 키 (timestamp 제외)
    - StatusReporter    : 보고 스레드 + MQTT 송신
    - 모듈 공개 함수     : start / stop / set_state / publish_now / last_sent
    - main()            : 단독 실행용 (cmd_receiver와 함께 띄워 Enter = 교차로 도착 흉내)
연동모듈:
    - cmd_receiver : snapshot()에서 current_node / node_seq / plan_id / last_reject를 읽는다
    - car.py (주행 모듈) : set_state() 호출, 또는 start(state_getter=lambda: car.state)
    - paho-mqtt (1.x, 2.x 모두 지원)

사용 예 (car/car.py 등 car 폴더의 주행 모듈에서):
    from control_mqtt import cmd_receiver, status_reporter
    cmd_receiver.start()
    status_reporter.start(state_getter=lambda: car.state)  # car.py 상태를 자동 변환
    ...
    status_reporter.stop(); cmd_receiver.stop()
"""

import json
import logging
import sys
import threading
import time

try:                       # car.py 등에서 패키지로 import: from control_mqtt import status_reporter
    from . import cmd_receiver
except ImportError:        # 단독 실행: python3 status_reporter.py
    import cmd_receiver

# ==========================================================
# [상수구역]
# ==========================================================
BROKER_HOST = cmd_receiver.BROKER_HOST   # 기본 MQTT 브로커 주소 (명령 수신과 같은 브로커)
BROKER_PORT = cmd_receiver.BROKER_PORT   # 기본 MQTT 브로커 포트
STATUS_TOPIC = "agv/car/status"          # 파이카 -> 관제 상태 토픽
STATUS_QOS = 1                           # 상태 송신 QoS
MQTT_KEEPALIVE = 30                      # keepalive (초)
MQTT_CLIENT_ID = "agv_car_status_reporter"  # 클라이언트 ID (cmd_receiver와 달라야 함)
RECONNECT_MIN_DELAY = 1                  # 재접속 대기 최소 (초)
RECONNECT_MAX_DELAY = 10                 # 재접속 대기 최대 (초)

REPORT_INTERVAL = 0.5                    # 주기 보고 간격 (초), 명세 0.2~0.5초
CHECK_INTERVAL = 0.02                    # 변화 감시 간격 (초)

STATE_MOVING = "MOVING"
STATE_STOP = "STOP"
VALID_STATES = (STATE_MOVING, STATE_STOP)
# car.py / car_1.py 의 self.state 값 -> 보고 state
# (표에 없는 이름이 오면 마지막 보고 값이 유지되므로, 상태가 추가되면 여기에도 추가할 것)
CAR_STATE_MAP = {
    # 공통
    "STOP": STATE_STOP,
    # car.py
    "HOLD": STATE_STOP,       # 교차로 정지 대기
    "FOLLOW": STATE_MOVING,
    "VERIFY": STATE_MOVING,
    "APPROACH": STATE_MOVING,
    "TURN": STATE_MOVING,
    "SETTLE": STATE_MOVING,
    "EXIT": STATE_MOVING,
    # car_1.py
    "J_HOLD": STATE_STOP,     # 교차로 정지 대기
    "DRIVE": STATE_MOVING,
    "STEER": STATE_MOVING,
    "J_VERIFY": STATE_MOVING,
    "J_APPROACH": STATE_MOVING,
    "J_ALIGN": STATE_MOVING,     # car.py(ver12): 교차로 직진 팔 정렬(제자리 회전)
    "J_PRE_TURN": STATE_MOVING,  # car.py(ver12): 회전 전 잠깐 정지
    "J_TURN": STATE_MOVING,
    "J_SETTLE": STATE_MOVING,
    "J_EXIT": STATE_MOVING,
    "R_DRIVE": STATE_MOVING,  # 후진 직진
    "R_STEER": STATE_MOVING,  # 후진 보정
    "R_EXIT": STATE_MOVING,   # 후진 교차로 이탈
}
# ==========================================================

log = logging.getLogger("status_reporter")


def to_report_state(state):
    """
    함수이름: to_report_state
    기능: "MOVING"/"STOP" 또는 car.py 상태 이름을 보고용 state로 바꾼다.
    인자: state (str): "MOVING"/"STOP" 또는 car.py 상태 이름 (대소문자 무시)
    리턴값: str: "MOVING" | "STOP" / 모르는 값이면 ValueError
    """
    if not isinstance(state, str):
        raise ValueError("state가 문자열 아님: %r" % (state,))
    key = state.strip().upper()
    if key in VALID_STATES:
        return key
    if key in CAR_STATE_MAP:
        return CAR_STATE_MAP[key]
    raise ValueError("알 수 없는 state: %r" % (state,))


def build_status(snapshot, state, now=None):
    """
    함수이름: build_status
    기능: cmd_receiver 스냅샷과 state로 관제에 보낼 상태 dict를 만든다.
    인자:
        snapshot (dict): cmd_receiver.snapshot() 결과
                         (current_node, node_seq, plan_id, last_reject 사용)
        state (str): "MOVING" | "STOP"
        now (float | None): timestamp (None이면 time.time())
    리턴값: dict: {"state", "passed_node", "node_seq", "plan_id", "last_reject", "timestamp"}
    """
    return {
        "state": state,
        "passed_node": snapshot.get("current_node"),
        "node_seq": snapshot.get("node_seq", 0),
        "plan_id": snapshot.get("plan_id"),
        "last_reject": snapshot.get("last_reject"),
        "timestamp": round(time.time() if now is None else now, 3),
    }


def status_key(payload):
    """
    함수이름: status_key
    기능:
        보낸(보낼) 상태 dict에서 "바뀌었나" 비교용 키를 만든다. timestamp는 뺀다.
        즉시 보고 판단·빠진 노드 보충·publish_now가 모두 이 함수를 써서 키 모양을 맞춘다.
    인자: payload (dict): build_status() 결과
    리턴값: tuple: (state, passed_node, node_seq, plan_id, last_reject 문자열)
                   node_seq는 항상 3번째 칸 (빠진 노드 보충이 [2]로 읽음)
    """
    reject = payload.get("last_reject")
    return (payload["state"], payload["passed_node"], payload["node_seq"],
            payload.get("plan_id"),
            None if reject is None else json.dumps(reject, sort_keys=True))


class StatusReporter:
    """
    클래스이름: StatusReporter
    기능:
        백그라운드 스레드에서 상태를 감시하다가 주기마다, 또는 노드·state가
        바뀌는 즉시 agv/car/status로 보낸다.
    주요속성:
        _snapshot_func (callable) : 노드 정보를 읽는 함수 (기본 cmd_receiver.snapshot)
        _state_getter (callable)  : state를 읽는 함수 (없으면 set_state 값 사용)
        _state (str)              : set_state()로 받은 state (기본 "STOP")
        _last_key (tuple)         : 마지막으로 보낸 내용의 status_key()
        _last_sent_time (float)   : 마지막 송신 시각 (monotonic)
        _last_payload (dict)      : 마지막으로 보낸 내용
        _send_func (callable)     : 실제 송신 함수 (기본 MQTT, 테스트에서 교체 가능)
        _lock (threading.Lock)    : 상태 보호용 락
    주요메서드:
        set_state(state)  : 주행 상태 알려 주기
        tick(now)         : 지금 보낼지 판단해서 보냄 (스레드가 주기적으로 호출)
        publish_now()     : 즉시 한 번 보냄
        start(host, port) / stop() : MQTT 연결 + 보고 스레드 시작·종료
    """

    def __init__(self, snapshot_func=None, state_getter=None, send_func=None,
                 interval=REPORT_INTERVAL):
        """
        함수이름: __init__
        기능: 보고기를 만든다 (아직 연결·스레드 시작은 안 함).
        인자:
            snapshot_func (callable | None): 노드 정보 함수 (None이면 cmd_receiver.snapshot)
            state_getter (callable | None): state를 돌려주는 함수 (car.py 상태 이름도 가능)
            send_func (callable | None): payload(dict)를 받아 보내는 함수 (None이면 MQTT)
            interval (float): 주기 보고 간격 (초)
        리턴값: 없음
        """
        self._snapshot_func = snapshot_func or cmd_receiver.snapshot
        self._state_getter = state_getter
        self._send_func = send_func or self._mqtt_send
        self._interval = interval
        self._lock = threading.Lock()
        self._state = STATE_STOP
        self._last_key = None
        self._last_sent_time = None
        self._last_payload = None
        self._sent_count = 0
        self._client = None
        self._connected = False
        self._thread = None
        self._stop_event = threading.Event()

    # ------------------------------------------------------
    # 주행 모듈이 부르는 함수
    # ------------------------------------------------------
    def set_state(self, state):
        """
        함수이름: set_state
        기능: 현재 주행 상태를 알려 준다 (state_getter를 안 쓸 때). 바뀌면 다음 tick에 바로 보냄.
        인자: state (str): "MOVING"/"STOP" 또는 car.py 상태 이름
        리턴값: 없음 (모르는 값이면 ValueError)
        """
        value = to_report_state(state)
        with self._lock:
            self._state = value

    def current_state(self):
        """
        함수이름: current_state
        기능: 지금 보고할 state를 구한다 (state_getter 우선, 실패하면 마지막 값 유지).
        인자: 없음
        리턴값: str: "MOVING" | "STOP"
        """
        if self._state_getter is not None:
            try:
                value = to_report_state(self._state_getter())
                with self._lock:
                    self._state = value
                return value
            except Exception as e:
                log.warning("state_getter 실패, 마지막 값 사용: %s", e)
        with self._lock:
            return self._state

    def last_sent(self):
        """
        함수이름: last_sent
        기능: 마지막으로 보낸 상태 내용 (디버깅용).
        인자: 없음
        리턴값: dict | None
        """
        with self._lock:
            return dict(self._last_payload) if self._last_payload else None

    # ------------------------------------------------------
    # 보내기 판단
    # ------------------------------------------------------
    def tick(self, now=None):
        """
        함수이름: tick
        기능:
            보낼 때가 됐는지 판단하고 보낸다.
            - 노드(passed_node/node_seq), state, plan_id, last_reject가 바뀌었으면 즉시
              (수락·거부가 생기면 0.5초를 기다리지 않고 바로 보고)
            - 아니면 마지막 송신 후 interval이 지났을 때
        인자: now (float | None): 현재 시각 (monotonic, None이면 time.monotonic())
        리턴값: dict | None: 보냈으면 보낸 내용, 안 보냈으면 None
        """
        now = time.monotonic() if now is None else now
        state = self.current_state()
        snap = self._snapshot_func()
        payload = build_status(snap, state)
        key = status_key(payload)

        with self._lock:
            changed = key != self._last_key
            due = self._last_sent_time is None or now - self._last_sent_time >= self._interval
            last_seq = self._last_key[2] if self._last_key else None
        if not (changed or due):
            return None

        # 한 감시 간격 안에 교차로를 2개 이상 지났으면 빠진 노드를 이력에서 꺼내 먼저 보낸다
        for missed in self._missed_payloads(snap, state, last_seq):
            if not self._send_func(missed):
                return None
            with self._lock:
                self._last_key = status_key(missed)
            log.info("상태 송신(빠진 노드 보충): %s", missed)

        if not self._send_func(payload):
            return None   # 연결 안 됨 등 -> 다음 tick에 다시 시도
        with self._lock:
            self._last_key = key
            self._last_sent_time = now
            self._last_payload = payload
            self._sent_count += 1
        if changed:
            log.info("상태 송신(변화): %s", payload)
        return payload

    @staticmethod
    def _missed_payloads(snap, state, last_seq):
        """
        함수이름: _missed_payloads
        기능:
            마지막으로 보낸 node_seq와 지금 node_seq 사이에 빠진 노드가 있으면
            스냅샷 이력(history, 최근 5개)에서 찾아 보낼 상태 목록을 만든다.
            plan_id·last_reject도 지금 값을 같이 넣는다
            (빠뜨리면 보충 메시지만 plan_id가 null로 나가 관제가 "계획 없음"으로 오해함).
        인자:
            snap (dict): cmd_receiver 스냅샷 (node_seq, history, plan_id, last_reject 사용)
            state (str): 보고 state
            last_seq (int | None): 마지막으로 보낸 node_seq (None이면 보충 안 함)
        리턴값: list[dict]: 오래된 것부터 순서대로 (없으면 빈 리스트)
        """
        seq = snap.get("node_seq", 0)
        history = snap.get("history") or []
        if last_seq is None or seq - last_seq <= 1:
            return []
        result = []
        for s in range(last_seq + 1, seq):
            back = seq - s + 1          # history[-1]이 seq, history[-2]가 seq-1 ...
            if back > len(history):
                continue                # 이력보다 오래된 건 알 수 없음
            node = history[-back][0]
            result.append(build_status({"current_node": node, "node_seq": s,
                                        "plan_id": snap.get("plan_id"),
                                        "last_reject": snap.get("last_reject")}, state))
        return result

    def publish_now(self):
        """
        함수이름: publish_now
        기능: 주기와 상관없이 지금 상태를 한 번 보낸다.
        인자: 없음
        리턴값: bool: 보냈으면 True
        """
        payload = build_status(self._snapshot_func(), self.current_state())
        ok = self._send_func(payload)
        if ok:
            with self._lock:
                self._last_key = status_key(payload)
                self._last_sent_time = time.monotonic()
                self._last_payload = payload
                self._sent_count += 1
        return bool(ok)

    # ------------------------------------------------------
    # MQTT + 스레드
    # ------------------------------------------------------
    def start(self, host=BROKER_HOST, port=BROKER_PORT):
        """
        함수이름: start
        기능:
            MQTT에 비동기로 연결하고 보고 스레드를 시작한다.
            브로커가 꺼져 있어도 예외 없이 돌아오며, 자동 재접속한다.
        인자: host (str), port (int)
        리턴값: 없음
        """
        if self._thread is not None:
            log.info("이미 시작됨")
            return
        if self._send_func == self._mqtt_send:
            client = _make_client()
            client.on_connect = self._on_connect
            client.on_disconnect = self._on_disconnect
            client.reconnect_delay_set(min_delay=RECONNECT_MIN_DELAY,
                                       max_delay=RECONNECT_MAX_DELAY)
            client.connect_async(host, port, keepalive=MQTT_KEEPALIVE)
            client.loop_start()
            self._client = client
            log.info("MQTT 연결 시도: %s:%s topic=%s", host, port, STATUS_TOPIC)
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, name="status_reporter", daemon=True)
        self._thread.start()

    def stop(self):
        """
        함수이름: stop
        기능: 보고 스레드를 멈추고 MQTT 연결을 끊는다.
        인자: 없음
        리턴값: 없음
        """
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None
        client = self._client
        if client is not None:
            self._client = None
            try:
                client.disconnect()
            finally:
                client.loop_stop()
        with self._lock:
            self._connected = False

    def _run(self):
        """
        함수이름: _run
        기능: 보고 스레드 본체. CHECK_INTERVAL마다 tick()을 부른다.
        인자: 없음
        리턴값: 없음
        """
        while not self._stop_event.is_set():
            try:
                self.tick()
            except Exception:  # 보고 실패로 스레드가 죽지 않도록
                log.exception("상태 보고 중 예외")
            self._stop_event.wait(CHECK_INTERVAL)

    def _mqtt_send(self, payload):
        """
        함수이름: _mqtt_send
        기능: 연결돼 있으면 payload를 JSON으로 agv/car/status에 보낸다.
        인자: payload (dict)
        리턴값: bool: 보냈으면 True (연결 안 됨이면 False)
        """
        client = self._client
        with self._lock:
            connected = self._connected
        if client is None or not connected:
            return False
        info = client.publish(STATUS_TOPIC, json.dumps(payload), qos=STATUS_QOS)
        return info.rc == 0

    # paho 1.x: (client, userdata, flags, rc) / 2.x: (..., reason_code, properties)
    def _on_connect(self, client, userdata, flags, rc, *args):
        """
        함수이름: _on_connect
        기능: 연결 성공 시 연결 상태 기록 후 바로 한 번 보고하도록 표시.
        인자: paho 콜백 인자 (1.x/2.x 모두)
        리턴값: 없음
        """
        if cmd_receiver._rc_value(rc) == 0:
            with self._lock:
                self._connected = True
                self._last_sent_time = None   # 다음 tick에 즉시 보고
            log.info("MQTT 연결됨 (상태 보고)")
        else:
            log.warning("MQTT 연결 실패: rc=%s", rc)

    def _on_disconnect(self, client, userdata, *args):
        """
        함수이름: _on_disconnect
        기능: 연결 끊김 기록 (재접속은 paho가 자동으로).
        인자: paho 콜백 인자 (1.x/2.x 모두)
        리턴값: 없음
        """
        with self._lock:
            self._connected = False
        if self._client is None:
            log.info("MQTT 연결 종료 (상태 보고)")
        else:
            log.warning("MQTT 연결 끊김 (상태 보고, 자동 재접속 시도): %s", args)


def _make_client():
    """
    함수이름: _make_client
    기능: paho-mqtt 1.x / 2.x 어느 쪽이든 동작하는 Client를 만든다.
    인자: 없음
    리턴값: paho.mqtt.client.Client
    """
    import paho.mqtt.client as mqtt

    kwargs = {"client_id": MQTT_CLIENT_ID, "clean_session": True}
    if hasattr(mqtt, "CallbackAPIVersion"):  # 2.x
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, **kwargs)
    return mqtt.Client(**kwargs)  # 1.x


# ==========================================================
# 모듈 공개 함수 (기본 인스턴스 하나)
# ==========================================================
_reporter = None


def start(host=BROKER_HOST, port=BROKER_PORT, state_getter=None):
    """
    함수이름: start
    기능: 기본 보고기를 만들고 MQTT 연결 + 보고 스레드를 시작한다.
    인자:
        host (str), port (int): 브로커
        state_getter (callable | None): state를 돌려주는 함수 (예: lambda: car.state)
    리턴값: 없음
    """
    global _reporter
    if _reporter is not None:
        log.info("이미 시작됨")
        return
    _reporter = StatusReporter(state_getter=state_getter)
    _reporter.start(host, port)


def stop():
    """
    함수이름: stop
    기능: 기본 보고기를 멈춘다.
    인자: 없음
    리턴값: 없음
    """
    global _reporter
    if _reporter is not None:
        _reporter.stop()
        _reporter = None


def set_state(state):
    """
    함수이름: set_state
    기능: 주행 상태를 알려 준다 (start 전이면 무시).
    인자: state (str): "MOVING"/"STOP" 또는 car.py 상태 이름
    리턴값: 없음
    """
    if _reporter is not None:
        _reporter.set_state(state)


def publish_now():
    """
    함수이름: publish_now
    기능: 지금 상태를 즉시 한 번 보낸다.
    인자: 없음
    리턴값: bool: 보냈으면 True
    """
    return _reporter.publish_now() if _reporter is not None else False


def last_sent():
    """
    함수이름: last_sent
    기능: 마지막으로 보낸 상태 내용.
    인자: 없음
    리턴값: dict | None
    """
    return _reporter.last_sent() if _reporter is not None else None


def main(argv=None):
    """
    함수이름: main
    기능:
        단독 실행용. python3 status_reporter.py [브로커IP] [포트]
        cmd_receiver와 함께 띄우고, Enter = 대기 명령 수락 + 교차로 도착(pop_next) 흉내.
        m = MOVING, s = STOP, q = 종료. 보낸 상태가 로그로 찍힌다.
    인자: argv (list[str] | None)
    리턴값: int: 종료 코드
    """
    argv = sys.argv[1:] if argv is None else argv
    host = argv[0] if len(argv) >= 1 else BROKER_HOST
    port = int(argv[1]) if len(argv) >= 2 else BROKER_PORT

    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s [%(name)s] %(message)s")
    cmd_receiver.start(host, port)
    start(host, port)
    print("Enter = 교차로 도착(하나 빼기), m = MOVING, s = STOP, q = 종료")
    try:
        while True:
            line = input().strip().lower()
            if line == "q":
                break
            if line == "m":
                set_state(STATE_MOVING)
            elif line == "s":
                set_state(STATE_STOP)
            else:
                cmd = cmd_receiver.take_pending()      # route_exec 흉내: 판단 없이 수락
                if cmd is not None:
                    cmd_receiver.accept(cmd)
                    print("[수락] %s plan_id=%s start_cmd=%s"
                          % (cmd["cmd_type"], cmd["plan_id"], cmd["start_cmd"]))
                print("[pop] %s" % (cmd_receiver.pop_next(),))
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop()
        cmd_receiver.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
