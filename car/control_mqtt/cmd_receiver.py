"""
모듈이름: cmd_receiver
역할:
    관제 디바이스가 MQTT(agv/control/cmd, QoS 1)로 보낸 경로 명령을 받아
    JSON을 파싱·검증하고, 대기칸(1칸, 최신만)에 둔다. (MQTT 규약 v0.6)
    리스트는 받는 순간 바꾸지 않는다. route_exec가 take_pending()으로 꺼내
    판단한 뒤 accept(cmd)를 부르면 그때 (노드, 행동) 리스트를 교체하고,
    reject(cmd, reason)를 부르면 기존 리스트를 그대로 둔 채 거부 내용을 기록한다.
    교차로에 도착했을 때 pop_next()를 호출하면 리스트 맨 앞 (노드, 행동)을 빼서
    "현재 행동"과 링버퍼(최근 실행 이력 5개)에 담아 둔다.
    수락·거부 판단, 실제 행동 실행(차 조종), 관제로 상태 보내기는
    이 모듈의 역할이 아니다.
주요구성:
    - [상수구역]          : 브로커 주소, 토픽, QoS, 허용 행동 등
    - CmdFormatError      : 메시지 형식 오류 예외
    - parse_payload()     : bytes/str -> 검증된 명령 dict (상태를 건드리지 않음)
    - CmdReceiver         : 대기칸·명령 리스트·현재 행동·이력 보관 + MQTT 수신 (Lock 보호)
    - 모듈 공개 함수       : take_pending / accept / reject / pop_next / remaining /
                            snapshot / handle_payload / start / stop (기본 인스턴스에 위임)
    - main()              : 단독 실행용 (Enter마다 대기 명령 수락 + 하나씩 빼서 출력)
연동모듈:
    - paho-mqtt (1.x, 2.x 모두 지원) : MQTT 수신
    - route_exec (실행 규칙) :
        take_pending()      -> 매 루프마다 호출, 명령 dict가 나오면 수락·거부 판단
        accept(cmd)         -> 수락: 리스트 교체 (start_cmd 실행은 route_exec가 함)
        reject(cmd, reason) -> 거부: 리스트는 그대로, last_reject 기록
        pop_next()          -> 교차로(HOLD) 도착 시에만 호출
    - 상태 보고 모듈 : snapshot() 값을 읽어 관제로 보고 (보고용 값일 뿐)

사용 예 (route_exec 등 car 폴더의 모듈에서):
    from control_mqtt import cmd_receiver
    cmd_receiver.start()                  # MQTT 연결 (백그라운드 스레드)
    ...
    cmd = cmd_receiver.take_pending()     # 매 루프: 대기 명령 꺼내기 (없으면 None)
    if cmd is not None:
        if 수락:
            cmd_receiver.accept(cmd)      # 리스트 교체 후 cmd["start_cmd"] 실행
        else:
            cmd_receiver.reject(cmd, "STALE_BASE_NODE_SEQ")
    ...
    item = cmd_receiver.pop_next()        # 교차로(HOLD)에서 호출
    if item is not None:
        node, action = item
    ...
    cmd_receiver.stop()
"""

import collections
import json
import logging
import sys
import threading
import time

# ==========================================================
# [상수구역]
# ==========================================================
BROKER_HOST = "192.168.20.36"      # 기본 MQTT 브로커 주소
BROKER_PORT = 1883                 # 기본 MQTT 브로커 포트
CMD_TOPIC = "agv/control/cmd"      # 관제 -> 파이카 명령 토픽
CMD_QOS = 1                        # 명령 토픽 구독 QoS
MQTT_KEEPALIVE = 30                # keepalive (초)
MQTT_CLIENT_ID = "agv_car_cmd_receiver"  # 클라이언트 ID
MQTT_CLEAN_SESSION = True          # True: 재접속 시 끊긴 동안의 메시지는 받지 않음
RECONNECT_MIN_DELAY = 1            # 재접속 대기 최소 (초)
RECONNECT_MAX_DELAY = 10           # 재접속 대기 최대 (초)

CMD_TYPE_PATH = "PATH"             # 경로 명령
CMD_TYPE_STOP = "STOP"             # 정지 명령
VALID_CMD_TYPES = (CMD_TYPE_PATH, CMD_TYPE_STOP)
VALID_ACTIONS = ("S", "L", "R", "B", "P")  # 직진/좌/우/후진(회차)/정지
STOP_START_CMD = "P"               # STOP 수신 시 start_cmd 값

HISTORY_SIZE = 5                   # 링버퍼(최근 실행 이력) 크기

# handle_payload() 결과 값
RESULT_PATH = "PATH"               # 새 경로가 대기칸에 들어감 (리스트는 accept 때 바뀜)
RESULT_STOP = "STOP"               # 정지가 대기칸에 들어감 (리스트는 accept 때 비워짐)
RESULT_DUPLICATE = "DUPLICATE"     # plan_id가 받은 최대 이하 (재전달·옛 명령) -> 버림
RESULT_ERROR = "ERROR"             # 형식 오류 -> 반영 안 함
# ==========================================================

log = logging.getLogger("cmd_receiver")


class CmdFormatError(ValueError):
    """
    클래스이름: CmdFormatError
    기능: 명령 메시지 형식 오류를 나타내는 예외. 메시지는 로그에 그대로 남긴다.
    주요속성: (ValueError와 동일)
    주요메서드: (없음)
    """


def parse_payload(payload):
    """
    함수이름: parse_payload
    기능:
        MQTT payload를 JSON으로 풀고 명세대로 검증해 정규화된 dict를 만든다.
        내부 상태는 건드리지 않는다 (순수 함수).
    인자:
        payload (bytes | bytearray | str): 수신한 메시지 본문
    리턴값:
        dict: {"cmd_type": "PATH"|"STOP", "plan_id": int|None,
               "base_node_seq": int|None, "start_cmd": str,
               "pairs": [(node, action), ...]}
        PATH는 plan_id·base_node_seq가 반드시 정수 (STOP은 plan_id 선택, base_node_seq None)
        형식 오류면 CmdFormatError 발생
    """
    if isinstance(payload, (bytes, bytearray)):
        try:
            payload = bytes(payload).decode("utf-8")
        except UnicodeDecodeError as e:
            raise CmdFormatError("UTF-8 디코딩 실패: %s" % e)
    if not isinstance(payload, str):
        raise CmdFormatError("payload 타입이 bytes/str 아님: %s" % type(payload).__name__)

    try:
        msg = json.loads(payload)
    except ValueError as e:
        raise CmdFormatError("JSON 아님: %s" % e)
    if not isinstance(msg, dict):
        raise CmdFormatError("JSON 객체({})가 아님: %s" % type(msg).__name__)

    # cmd_type: 없으면 PATH
    cmd_type = msg.get("cmd_type", CMD_TYPE_PATH)
    if cmd_type not in VALID_CMD_TYPES:
        raise CmdFormatError("cmd_type 이상: %r" % (cmd_type,))

    # plan_id: 있으면 정수 (bool 제외). PATH는 아래에서 필수 검사
    plan_id = msg.get("plan_id")
    if plan_id is not None and (isinstance(plan_id, bool) or not isinstance(plan_id, int)):
        raise CmdFormatError("plan_id가 정수 아님: %r" % (plan_id,))

    if cmd_type == CMD_TYPE_STOP:
        # STOP: 리스트는 비우고 start_cmd는 P로 고정 (nodes/commands 내용은 무시)
        # 정지는 위치와 상관없이 안전하므로 base_node_seq는 보지 않는다
        return {"cmd_type": CMD_TYPE_STOP, "plan_id": plan_id, "base_node_seq": None,
                "start_cmd": STOP_START_CMD, "pairs": []}

    # PATH는 plan_id 필수 (항목 1: 받은 최대 번호로 옛 명령을 거른다)
    if plan_id is None:
        raise CmdFormatError("PATH에 plan_id 없음")

    # base_node_seq: PATH 필수, 0 이상 정수 (bool 제외). 비교는 route_exec가 함 (항목 2)
    base_node_seq = msg.get("base_node_seq")
    if (isinstance(base_node_seq, bool) or not isinstance(base_node_seq, int)
            or base_node_seq < 0):
        raise CmdFormatError("base_node_seq 이상: %r" % (base_node_seq,))

    start_cmd = msg.get("start_cmd")
    if start_cmd not in VALID_ACTIONS:
        raise CmdFormatError("start_cmd 이상: %r" % (start_cmd,))

    nodes = msg.get("nodes")
    commands = msg.get("commands")
    if not isinstance(nodes, list):
        raise CmdFormatError("nodes가 리스트 아님: %r" % (nodes,))
    if not isinstance(commands, list):
        raise CmdFormatError("commands가 리스트 아님: %r" % (commands,))
    if len(nodes) != len(commands):
        raise CmdFormatError("nodes(%d)와 commands(%d) 길이 다름" % (len(nodes), len(commands)))
    for i, node in enumerate(nodes):
        if not isinstance(node, str) or not node:
            raise CmdFormatError("nodes[%d] 이상: %r" % (i, node))
    for i, action in enumerate(commands):
        if action not in VALID_ACTIONS:
            raise CmdFormatError("commands[%d] 이상: %r" % (i, action))

    return {"cmd_type": CMD_TYPE_PATH, "plan_id": plan_id, "base_node_seq": base_node_seq,
            "start_cmd": start_cmd, "pairs": list(zip(nodes, commands))}


class CmdReceiver:
    """
    클래스이름: CmdReceiver
    기능:
        명령 수신(MQTT) -> 파싱 -> 대기칸 보관, 수락 시 리스트 교체,
        그리고 교차로에서 하나씩 빼기.
        MQTT 콜백 스레드와 메인 루프가 같은 값을 쓰므로 모든 상태는 _lock으로 보호한다.
    주요속성:
        _pending (dict | None)         : 대기칸 1칸. 검증은 통과했지만 아직 수락·거부 전인
                                         가장 최신 명령 (새 명령이 오면 덮어씀)
        _queue (deque[(node, action)]) : 아직 실행 안 한 (노드, 행동) 리스트 (accept 때만 교체)
        _current (tuple | None)        : 마지막으로 뺀 (노드, 행동) = 현재 행동
                                         (노드 = 지금 막 도착한 노드, 관제 보고의 passed_node.
                                          리스트가 빈 채로 도착하면 (None, None))
        _node_seq (int)                : 교차로에 도착(pop_next)할 때마다 1 증가 (리스트가 비어도)
        _history (deque, maxlen=5)     : 최근 도착 이력 링버퍼 (빈 리스트 도착은 (None, None))
        _plan_id (int | None)          : 지금 실행 중인 계획 번호 (accept 때만 바뀜, 상태 보고용)
        _max_plan_id (int)             : 지금까지 받은 가장 큰 plan_id (중복·옛 명령 거르기용)
        _last_reject (dict | None)     : 마지막 거부 {"plan_id", "reason"} (상태 보고용)
        _lock (threading.Lock)         : 상태 보호용 락
        _client                        : paho MQTT 클라이언트 (start() 후)
    주요메서드:
        handle_payload(payload) : 메시지 하나를 검증해 대기칸에 넣음 (MQTT 없이도 호출 가능)
        take_pending()          : 대기칸 명령을 꺼내고 칸을 비움
        accept(cmd)             : 수락 -> 리스트 교체 (STOP이면 비움)
        reject(cmd, reason)     : 거부 -> 리스트 유지, last_reject 기록
        pop_next()              : 맨 앞 (노드, 행동)을 빼서 현재 행동/이력에 담고 반환
        remaining()             : 남은 개수 (보고용)
        snapshot()              : 현재 상태 dict
        start(host, port) / stop() : MQTT 연결·해제
    """

    def __init__(self):
        """
        함수이름: __init__
        기능: 빈 상태로 초기화한다.
        인자: 없음
        리턴값: 없음
        """
        self._lock = threading.Lock()
        self._pending = None
        self._queue = collections.deque()
        self._current = None
        self._node_seq = 0
        self._history = collections.deque(maxlen=HISTORY_SIZE)
        self._plan_id = None
        self._max_plan_id = 0      # 관제 번호는 시각 기반이라 항상 0보다 큼
        self._last_reject = None
        self._cmd_type = None
        self._last_rx_time = None
        self._last_error = None
        self._rx_count = 0
        self._error_count = 0
        self._dup_count = 0
        self._connected = False
        self._client = None

    # ------------------------------------------------------
    # 메시지 반영
    # ------------------------------------------------------
    def handle_payload(self, payload):
        """
        함수이름: handle_payload
        기능:
            메시지 하나를 파싱·검증해서 대기칸(1칸)에 넣는다. 리스트는 바꾸지 않는다.
            - plan_id가 있고 지금까지 받은 최대 번호 이하면 버림 (PATH·STOP 모두)
              (QoS 1 재전달, 덮이거나 거부된 옛 명령의 재전송을 걸러냄)
            - 통과하면 최대 번호를 올리고 대기칸에 넣음 (이미 있으면 덮어씀)
              최대 번호는 나중에 거부돼도 내리지 않는다
            - 형식 오류: 반영하지 않고 로그만 남김
            실제 리스트 교체는 route_exec가 accept(cmd)를 부를 때 일어난다.
            MQTT 콜백에서도, 테스트·디버깅용으로 직접 호출해도 된다.
        인자:
            payload (bytes | bytearray | str): JSON 메시지
        리턴값:
            str: RESULT_PATH | RESULT_STOP | RESULT_DUPLICATE | RESULT_ERROR
        """
        try:
            cmd = parse_payload(payload)
        except CmdFormatError as e:
            with self._lock:
                self._error_count += 1
                self._last_error = str(e)
            log.warning("형식 오류, 무시: %s | payload=%r", e, _short(payload))
            return RESULT_ERROR

        plan_id = cmd["plan_id"]
        with self._lock:
            self._rx_count += 1
            self._last_rx_time = time.time()

            if plan_id is not None and plan_id <= self._max_plan_id:
                self._dup_count += 1
                result = RESULT_DUPLICATE
                max_plan_id = self._max_plan_id
            else:
                if plan_id is not None:
                    self._max_plan_id = plan_id
                self._pending = cmd
                result = RESULT_STOP if cmd["cmd_type"] == CMD_TYPE_STOP else RESULT_PATH

        if result == RESULT_DUPLICATE:
            log.info("plan_id=%s 가 받은 최대(%s) 이하, 버림", plan_id, max_plan_id)
        elif result == RESULT_STOP:
            log.info("STOP 수신 -> 대기칸: plan_id=%s", plan_id)
        else:
            log.info("PATH 수신 -> 대기칸: plan_id=%s base_node_seq=%s start_cmd=%s 경로=%s",
                     plan_id, cmd["base_node_seq"], cmd["start_cmd"], cmd["pairs"])
        return result

    # ------------------------------------------------------
    # route_exec가 호출하는 함수들
    # ------------------------------------------------------
    def take_pending(self):
        """
        함수이름: take_pending
        기능: 대기칸의 명령을 꺼내 주고 칸을 비운다. route_exec가 매 루프 호출한다.
        인자: 없음
        리턴값:
            dict: parse_payload() 결과 그대로 (cmd_type, plan_id, base_node_seq,
                  start_cmd, pairs) / 대기 명령이 없으면 None
        """
        with self._lock:
            cmd, self._pending = self._pending, None
        return cmd

    def accept(self, cmd):
        """
        함수이름: accept
        기능:
            route_exec가 수락한 명령을 반영한다.
            - PATH: 리스트를 통째로 교체, 실행 중 계획 번호 = plan_id
            - STOP: 리스트 비움, 실행 중 계획 번호 = None
                    (현재 행동은 유지: 차는 마지막 도착 노드에 그대로 있으므로 위치 보고에 필요)
            start_cmd 실행은 route_exec가 한다. node_seq·이력은 그대로 이어진다.
        인자:
            cmd (dict): take_pending()으로 꺼낸 명령
        리턴값: 없음
        """
        with self._lock:
            self._cmd_type = cmd["cmd_type"]
            if cmd["cmd_type"] == CMD_TYPE_STOP:
                self._queue.clear()
                self._plan_id = None
            else:
                self._queue = collections.deque(cmd["pairs"])
                self._plan_id = cmd["plan_id"]
            remaining = len(self._queue)
        log.info("수락: %s plan_id=%s start_cmd=%s (남은 %d개)",
                 cmd["cmd_type"], cmd["plan_id"], cmd["start_cmd"], remaining)

    def reject(self, cmd, reason):
        """
        함수이름: reject
        기능: route_exec가 거부한 명령을 기록한다. 리스트와 실행 중 계획은 그대로 둔다.
        인자:
            cmd (dict): take_pending()으로 꺼낸 명령
            reason (str): 거부 이유 (예: "STALE_BASE_NODE_SEQ", "TURN_OUTSIDE_JUNCTION")
        리턴값: 없음
        """
        with self._lock:
            self._last_reject = {"plan_id": cmd.get("plan_id"), "reason": reason}
        log.info("거부: plan_id=%s 이유=%s (기존 리스트 유지)", cmd.get("plan_id"), reason)

    # ------------------------------------------------------
    # 교차로에서 호출하는 함수
    # ------------------------------------------------------
    def pop_next(self):
        """
        함수이름: pop_next
        기능:
            교차로(HOLD) 도착 시 주행 모듈이 호출한다. node_seq를 1 올리고,
            리스트 맨 앞 (노드, 행동)을 빼서 "현재 행동"으로 두고 링버퍼에 기록한다.
            리스트가 비어 있어도 교차로에 도착한 것이므로 node_seq는 올리고,
            어느 노드인지 모르므로 현재 행동과 이력에 (None, None)을 넣는다.
            (빠진 노드 보충이 "이력 마지막 = 지금 node_seq"를 전제로 하기 때문)
        인자: 없음
        리턴값:
            tuple(str, str): (노드, 행동) / 리스트가 비었으면 None (차는 그 자리에서 대기)
        """
        with self._lock:
            self._node_seq += 1
            seq = self._node_seq
            if not self._queue:
                self._current = (None, None)
                self._history.append((None, None))
                item = None
                left = 0
            else:
                item = self._queue.popleft()
                self._current = item
                self._history.append(item)
                left = len(self._queue)
        if item is None:
            log.warning("빈 리스트로 교차로 도착: node_seq=%d, 노드 이름 모름", seq)
        else:
            log.info("pop: %s -> %s (node_seq=%d, 남은 %d개)", item[0], item[1], seq, left)
        return item

    def remaining(self):
        """
        함수이름: remaining
        기능: 남은 (노드, 행동) 개수. 보고용이며 이 값으로 멈추지 않는다.
        인자: 없음
        리턴값: int
        """
        with self._lock:
            return len(self._queue)

    def snapshot(self):
        """
        함수이름: snapshot
        기능: 현재 상태를 복사한 dict를 만든다 (보고·디버깅용).
        인자: 없음
        리턴값:
            dict: cmd_type, plan_id (실행 중 계획), max_plan_id, last_reject,
                  pending (대기칸 명령 복사본, 디버깅용), current,
                  current_node (= passed_node, 없으면 None), node_seq, queue,
                  remaining, history, connected, rx_count, dup_count,
                  error_count, last_error, last_rx_time
        """
        with self._lock:
            return {
                "cmd_type": self._cmd_type,
                "plan_id": self._plan_id,
                "max_plan_id": self._max_plan_id,
                "last_reject": dict(self._last_reject) if self._last_reject else None,
                "pending": dict(self._pending) if self._pending else None,
                "current": self._current,
                "current_node": self._current[0] if self._current else None,
                "node_seq": self._node_seq,
                "queue": list(self._queue),
                "remaining": len(self._queue),
                "history": list(self._history),
                "connected": self._connected,
                "rx_count": self._rx_count,
                "dup_count": self._dup_count,
                "error_count": self._error_count,
                "last_error": self._last_error,
                "last_rx_time": self._last_rx_time,
            }

    # ------------------------------------------------------
    # MQTT
    # ------------------------------------------------------
    def start(self, host=BROKER_HOST, port=BROKER_PORT):
        """
        함수이름: start
        기능:
            MQTT 브로커에 비동기로 연결하고 백그라운드 스레드에서 수신을 시작한다.
            브로커가 꺼져 있어도 예외 없이 돌아오며, 연결될 때까지 자동 재시도한다.
            (재접속 때마다 on_connect에서 다시 구독)
        인자:
            host (str): 브로커 주소 (기본 BROKER_HOST)
            port (int): 브로커 포트 (기본 BROKER_PORT)
        리턴값: 없음
        """
        if self._client is not None:
            log.info("이미 시작됨")
            return
        client = _make_client()
        client.on_connect = self._on_connect
        client.on_disconnect = self._on_disconnect
        client.on_message = self._on_message
        client.reconnect_delay_set(min_delay=RECONNECT_MIN_DELAY, max_delay=RECONNECT_MAX_DELAY)
        client.connect_async(host, port, keepalive=MQTT_KEEPALIVE)
        client.loop_start()
        self._client = client
        log.info("MQTT 연결 시도: %s:%s topic=%s", host, port, CMD_TOPIC)

    def stop(self):
        """
        함수이름: stop
        기능: MQTT 연결을 끊고 수신 스레드를 멈춘다. 보관 중인 리스트는 그대로 둔다.
        인자: 없음
        리턴값: 없음
        """
        client = self._client
        if client is None:
            return
        self._client = None
        try:
            client.disconnect()
        finally:
            client.loop_stop()
        with self._lock:
            self._connected = False
        log.info("MQTT 해제")

    # paho 1.x: (client, userdata, flags, rc)
    # paho 2.x: (client, userdata, flags, reason_code, properties)
    def _on_connect(self, client, userdata, flags, rc, *args):
        """
        함수이름: _on_connect
        기능: 연결 결과 처리. 성공이면 명령 토픽을 QoS 1로 구독한다.
        인자: paho 콜백 인자 (1.x/2.x 모두 받도록 *args)
        리턴값: 없음
        """
        code = _rc_value(rc)
        if code == 0:
            with self._lock:
                self._connected = True
            client.subscribe(CMD_TOPIC, qos=CMD_QOS)
            log.info("MQTT 연결됨, 구독: %s (QoS %d)", CMD_TOPIC, CMD_QOS)
        else:
            log.warning("MQTT 연결 실패: rc=%s", rc)

    # paho 1.x: (client, userdata, rc)
    # paho 2.x: (client, userdata, flags, reason_code, properties)
    def _on_disconnect(self, client, userdata, *args):
        """
        함수이름: _on_disconnect
        기능: 연결 끊김 기록. 재접속은 paho loop가 자동으로 한다.
        인자: paho 콜백 인자 (1.x/2.x 모두 받도록 *args)
        리턴값: 없음
        """
        with self._lock:
            self._connected = False
        if self._client is None:   # stop()으로 직접 끊은 경우
            log.info("MQTT 연결 종료")
        else:
            log.warning("MQTT 연결 끊김 (자동 재접속 시도): %s", args)

    def _on_message(self, client, userdata, message):
        """
        함수이름: _on_message
        기능: 수신 메시지를 handle_payload()로 넘긴다. 예외가 나도 수신 스레드는 살린다.
        인자: paho 콜백 인자 (message.payload 사용)
        리턴값: 없음
        """
        try:
            self.handle_payload(message.payload)
        except Exception:  # 콜백 스레드가 죽지 않도록
            log.exception("메시지 처리 중 예외")


def _make_client():
    """
    함수이름: _make_client
    기능: paho-mqtt 1.x / 2.x 어느 쪽이든 동작하는 Client를 만든다.
    인자: 없음
    리턴값: paho.mqtt.client.Client
    """
    import paho.mqtt.client as mqtt  # 테스트(handle_payload만)에서는 paho 없이도 import 가능하도록

    kwargs = {"client_id": MQTT_CLIENT_ID, "clean_session": MQTT_CLEAN_SESSION}
    if hasattr(mqtt, "CallbackAPIVersion"):  # 2.x
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, **kwargs)
    return mqtt.Client(**kwargs)  # 1.x


def _rc_value(rc):
    """
    함수이름: _rc_value
    기능: paho 1.x의 int rc와 2.x의 ReasonCode를 정수로 맞춘다.
    인자: rc (int | ReasonCode)
    리턴값: int (0이면 성공)
    """
    if isinstance(rc, int):
        return rc
    value = getattr(rc, "value", None)
    if isinstance(value, int):
        return value
    return 0 if not getattr(rc, "is_failure", True) else -1


def _short(payload, limit=200):
    """
    함수이름: _short
    기능: 로그에 남길 payload를 일정 길이로 자른다.
    인자: payload (any), limit (int): 최대 길이
    리턴값: str
    """
    text = repr(payload)
    return text if len(text) <= limit else text[:limit] + "...(생략)"


# ==========================================================
# 모듈 공개 함수 (기본 인스턴스 하나에 위임)
# ==========================================================
_receiver = CmdReceiver()


def handle_payload(payload):
    """
    함수이름: handle_payload
    기능: 기본 인스턴스에 메시지 하나를 반영 (CmdReceiver.handle_payload 참고).
    인자: payload (bytes | str)
    리턴값: str: "PATH" | "STOP" | "DUPLICATE" | "ERROR"
    """
    return _receiver.handle_payload(payload)


def take_pending():
    """
    함수이름: take_pending
    기능: 대기칸 명령을 꺼내고 칸을 비운다 (CmdReceiver.take_pending 참고).
    인자: 없음
    리턴값: dict 또는 None
    """
    return _receiver.take_pending()


def accept(cmd):
    """
    함수이름: accept
    기능: 수락한 명령을 반영한다 (CmdReceiver.accept 참고).
    인자: cmd (dict): take_pending()으로 꺼낸 명령
    리턴값: 없음
    """
    _receiver.accept(cmd)


def reject(cmd, reason):
    """
    함수이름: reject
    기능: 거부한 명령을 기록한다 (CmdReceiver.reject 참고).
    인자: cmd (dict), reason (str)
    리턴값: 없음
    """
    _receiver.reject(cmd, reason)


def pop_next():
    """
    함수이름: pop_next
    기능: 교차로 도착 처리. 맨 앞 (노드, 행동)을 빼서 현재 행동/링버퍼에 담는다 (교차로 HOLD에서 호출).
    인자: 없음
    리턴값: (노드, 행동) 또는 None
    """
    return _receiver.pop_next()


def remaining():
    """
    함수이름: remaining
    기능: 남은 (노드, 행동) 개수 (보고용, 이 값으로 멈추지 않음).
    인자: 없음
    리턴값: int
    """
    return _receiver.remaining()


def snapshot():
    """
    함수이름: snapshot
    기능: 현재 상태 dict (CmdReceiver.snapshot 참고).
    인자: 없음
    리턴값: dict
    """
    return _receiver.snapshot()


def start(host=BROKER_HOST, port=BROKER_PORT):
    """
    함수이름: start
    기능: MQTT 연결 시작 (백그라운드 수신).
    인자: host (str), port (int)
    리턴값: 없음
    """
    _receiver.start(host, port)


def stop():
    """
    함수이름: stop
    기능: MQTT 연결 해제.
    인자: 없음
    리턴값: 없음
    """
    _receiver.stop()


def main(argv=None):
    """
    함수이름: main
    기능:
        단독 실행용. python3 cmd_receiver.py [브로커IP] [포트]
        MQTT로 명령을 받고, Enter를 누를 때마다 대기 명령이 있으면 판단 없이 수락하고
        하나씩 빼서 출력한다 (route_exec 흉내). s = 상태 출력, q = 종료.
    인자: argv (list[str] | None): 명령행 인자 (None이면 sys.argv[1:])
    리턴값: int: 종료 코드
    """
    argv = sys.argv[1:] if argv is None else argv
    host = argv[0] if len(argv) >= 1 else BROKER_HOST
    port = int(argv[1]) if len(argv) >= 2 else BROKER_PORT

    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s [%(levelname)s] %(message)s")
    start(host, port)
    print("Enter = 하나 빼기 (교차로 도착 흉내), s = 상태, q = 종료")
    try:
        while True:
            line = input().strip().lower()
            if line == "q":
                break
            if line == "s":
                print(snapshot())
                continue
            cmd = take_pending()
            if cmd is not None:
                accept(cmd)
                print("[수락] %s plan_id=%s start_cmd=%s"
                      % (cmd["cmd_type"], cmd["plan_id"], cmd["start_cmd"]))
            item = pop_next()
            if item is None:
                print("[pop] 리스트 비어 있음 (남은 0개)")
            else:
                print("[pop] 노드=%s 행동=%s (남은 %d개)" % (item[0], item[1], remaining()))
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
