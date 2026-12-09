import sys
import time
import select
import termios
import tty
import traceback
import socket
import threading
import queue
import json
import re
import codecs

from motor import Ordinary_Car
from infrared import Infrared


# ==========================================
# 0. 상태 머신 정의
# ==========================================
#
#  [라인트레이싱 상태] - 매 주기 센서값(IR)으로 결정
#
#    IR == 2       -> DRIVE : 정상 직진 (4바퀴 동일 출력)
#    IR == 7       -> 교차로 시퀀스 진입 (정지)
#    그 외 전부    -> STEER : 뒷바퀴 출력 유지 + 앞바퀴 좌우 차등으로 조향
#                    (1, 3, 4, 5, 6, 0)
#
#  [교차로 시퀀스] - 시간 / 키 입력으로 진행
#
#    J_VERIFY -> J_APPROACH -> J_HOLD --(w)--> J_EXIT
#                                     --(a/d)-> J_TURN -> J_SETTLE -> J_EXIT
#                                     --(x)--> R_EXIT -> R_DRIVE / R_STEER
#    J_EXIT 에서 라인을 다시 잡으면 DRIVE / STEER 로 복귀
#
#  [후진 라인트레이싱] - x 키로 시작 (정지 상태 / 교차로 대기 상태)
#
#    IR == 2       -> R_DRIVE : 후진 직진
#    IR == 7       -> 교차로 시퀀스 진입 (전진과 같은 J_VERIFY -> J_APPROACH -> J_HOLD)
#                     후진으로 도착해도 전진으로 도착했을 때와 같은 위치에 멈춤
#    그 외         -> R_STEER : 차 앞부분(센서)이 라인 쪽으로 오도록 좌우 차등 후진
#    IR == 0 이 REVERSE_LOST_STOP_TIME 이상 -> 자동 정지 (후진은 탐색하지 않음)
#
#    ※ 센서가 차 앞쪽에 있어서 후진할 때는 센서가 '꼬리' 쪽이 됨.
#      센서는 라인 위에 붙어 있어도 진행 방향(차 뒤쪽)은 조금씩 틀어질 수 있으므로
#      후진은 느리게, 교차로 한두 구간 정도의 짧은 거리에 쓰는 것을 권장.
#
#  [교차로 대기(J_HOLD) 키] - 전진 / 후진으로 도착한 경우 모두 동일
#    w = 전진 직진 / x = 후진 직진 / a = 좌회전 / d = 우회전
#
#  [관제 지침] - 관제파이(디바이스)에서 Wi-Fi(TCP)로 수신 (3-2. 관제 통신 설정 참고)
#    메시지 1개에서 행동 지침 1개만 뽑아서 실행
#    s = 직진 / l = 좌회전 / r = 우회전 / p = 정지 / b = 후진
#    키보드 조작도 그대로 사용 가능 (키보드 s 는 '정지' 이므로 관제 s 와 다름)
#
#  STOP : 정지 (시작 대기 / s 키)
#
#  센서 비트 (REVERSE_SENSOR 보정 후)
#    4 = 왼쪽(100), 2 = 가운데(010), 1 = 오른쪽(001)

ST_STOP = "STOP"
ST_DRIVE = "DRIVE"
ST_STEER = "STEER"
ST_J_VERIFY = "J_VERIFY"
ST_J_APPROACH = "J_APPROACH"
ST_J_HOLD = "J_HOLD"
ST_J_TURN = "J_TURN"
ST_J_SETTLE = "J_SETTLE"
ST_J_EXIT = "J_EXIT"
ST_R_DRIVE = "R_DRIVE"
ST_R_STEER = "R_STEER"
ST_R_EXIT = "R_EXIT"

FOLLOW_STATES = (ST_DRIVE, ST_STEER)
REVERSE_STATES = (ST_R_DRIVE, ST_R_STEER)

# 센서값 분류 결과
EV_DRIVE = "DRIVE"
EV_JUNCTION = "JUNCTION"
EV_STEER = "STEER"

# 조향 단계
LV_NONE = "NONE"        # 조향 없음 (직진)
LV_SOFT = "SOFT"        # 약한 조향 (IR 4 / 1)
LV_HARD = "HARD"        # 강한 조향 (IR 6 / 3)
LV_SEARCH = "SEARCH"    # 라인 놓침 (IR 0) 탐색


# ==========================================
# 1. 주행 출력 설정
# ==========================================

# DRIVE (IR=2): 4바퀴 동일
FORWARD_SPEED = 450

# STEER 프로파일: (앞-안쪽, 앞-바깥쪽, 뒤-안쪽, 뒤-바깥쪽)
#   좌회전 -> 안쪽 = 왼쪽 바퀴, 바깥쪽 = 오른쪽 바퀴
#   우회전 -> 반대
#
#   [헛돌기 대책]
#   - 바깥쪽 뒷바퀴도 같이 밀어준다 (좌회전이면 오른쪽 뒷바퀴 가속)
#     -> 회전력이 앞바퀴 한 개에 몰리지 않고 바깥쪽 앞/뒤 두 바퀴로 분산
#   - 안쪽 앞바퀴는 역회전 대신 저속 정회전
#     -> 역회전은 차를 그 자리에 세우는 힘이 커서 바닥에서 쉽게 헛돔
#   - 바깥쪽 앞바퀴 최대값을 낮춤 (한 바퀴에 큰 토크 = 미끄러짐)
STEER_PROFILE = {
    #            앞in  앞out  뒤in  뒤out
    LV_SOFT:   (150,  750,   150,  650),
    LV_HARD:   (-100,  950,   0,  850),
    LV_SEARCH: (-500,  1000,  0,  900),
}

# 조향 중 뒷바퀴 최소 출력 (조향 중 뒷바퀴는 절대 정지/역회전하지 않음)
REAR_MIN_SPEED = 0

# 앞-안쪽 바퀴 최소 출력
#   0  = 역회전 금지 (권장, 헛돌기 방지)
#   음수 = 역회전 허용 (바닥 마찰이 좋아 더 급하게 꺾어야 할 때만)
FRONT_INNER_MIN = -500

# 라인 놓침(IR=0) + 마지막 방향이 중앙일 때 직진 탐색 속도
SEARCH_FORWARD_SPEED = 350

# IR 값 -> (방향, 조향 단계)   방향: -1 왼쪽 / 1 오른쪽
STEER_TABLE = {
    4: (-1, LV_HARD),
    6: (-1, LV_SOFT),
    1: (1, LV_HARD),
    3: (1, LV_SOFT),
}

# ------------------------------------------
# 정체(헛돌기) 탈출 킥
# ------------------------------------------
# 엔코더가 없으므로 "같은 조향 센서값이 오래 안 바뀜" = 차가 멈춘 것으로 추정.
# 감지되면 짧게 4바퀴 모두 정회전으로 밀어 정지마찰을 끊고 다시 조향.
KICK_ENABLE = True
STALL_DETECT_TIME = 0.50    # 같은 값이 이 시간 이상 지속되면 정체로 판단
KICK_TIME = 0.10            # 킥 지속 시간
KICK_COOLDOWN = 0.40        # 킥 후 재감지 대기
#            앞in  앞out  뒤in  뒤out
KICK_PROFILE = (450, 850,   450,  850)

# 출력 상한 (세트장 크기 고려)
FOLLOW_MAX_SPEED = 1000

# 출력 변화량 제한 (주기당)
#   너무 크면 출력이 급변하면서 바퀴가 헛돌기 쉬움
FRONT_SLEW_STEP = 400
REAR_SLEW_STEP = 300

# 짧은 IR=0 공백에서는 이전 출력 유지
LINE_GAP_HOLD_TIME = 0.12

SENSOR_INTERVAL = 0.02
PRINT_INTERVAL = 0.10

REVERSE_SENSOR = True


# ==========================================
# 2. 교차로 설정
# ==========================================

JUNCTION_CONFIRM_TIME = 0.08
JUNCTION_REARM_TIME = 0.30

JUNCTION_APPROACH_SPEED = 450
JUNCTION_APPROACH_TIME = 0.35

JUNCTION_TURN_SPEED = 1800
JUNCTION_TURN_FORWARD_BIAS = 150 

LEFT_90_TIME = 0.75

RIGHT_90_TIME = 0.75

TURN_SETTLE_TIME = 0.10

STRAIGHT_EXIT_TIME = 0.30

TURN_EXIT_TIME = 0.30
TURN_EXIT_SPEED = 450


# ==========================================
# 3. 교차로 탈출
# ==========================================

EXIT_MIN_FORWARD_TIME = 0.12
EXIT_LINE_CONFIRM_TIME = 0.04

EXIT_EXTRA_SEARCH_TIME = 0.15
EXIT_SEARCH_SPEED = 300


# ==========================================
# 3-1. 후진 설정
# ==========================================

# 후진 직진 (IR=2) 출력 크기 (실제 출력은 음수)
#   후진은 센서가 꼬리 쪽이라 불안정 -> 전진보다 느리게
#   너무 낮아서 차가 안 움직이면 올릴 것
REVERSE_SPEED = 400

# 후진 조향 프로파일 (출력 크기, 실제 출력은 음수)
#   (앞-라인쪽, 앞-반대쪽, 뒤-라인쪽, 뒤-반대쪽)
#   라인쪽 = 센서에 라인이 보이는 쪽 (IR 4/6 -> 왼쪽, IR 1/3 -> 오른쪽)
#
#   후진 중 차 앞부분(센서)을 라인 쪽으로 돌리려면
#   '라인쪽' 바퀴를 더 빠르게 후진시켜야 함 (전진 조향과 세게 도는 쪽이 반대)
#     예) 라인이 왼쪽(IR=4): 왼쪽 -650 / 오른쪽 -150
#         -> 차가 반시계로 돌면서 앞부분이 왼쪽(라인 쪽)으로 이동
#   후진은 세게 꺾을수록 차 뒤쪽이 크게 휘므로 전진보다 약하게 시작
REVERSE_STEER_PROFILE = {
    #           앞line 앞opp  뒤line 뒤opp
    LV_SOFT:   (500,   300,   500,   300),   # IR 6 / 3
    LV_HARD:   (650,   150,   650,   150),   # IR 4 / 1
}

# 후진 중 라인 놓침(IR=0)
#   이 시간까지는 직전 출력 유지, 넘으면 자동 정지 (후진은 탐색하지 않음)
REVERSE_LOST_STOP_TIME = 0.40

# 후진으로 교차로 감지 후 위치 맞춤
#   센서(차 앞쪽)가 교차로를 볼 때 차 중심은 이미 교차로를 지나 있음
#   -> 정지 후 '전진'으로 이만큼 되돌아와서, 전진으로 도착했을 때와 같은 위치에 멈춤
#   후진 관성으로 더 밀려나 회전 후 라인이 어긋나면 조금 늘릴 것
#   0 으로 두면 센서가 교차로를 본 자리에서 바로 멈춤
REVERSE_JUNCTION_APPROACH_TIME = 0.35

# 교차로 대기에서 x (후진 직진 통과)
#   센서가 차 앞쪽이라 교차로 가로선을 센서가 지나가야 뒤쪽 라인을 볼 수 있음
#   가로선(7)을 지나기 전이면서 이 시간 전에 보이는 라인은 앞쪽 라인이므로 무시
REVERSE_EXIT_MIN_TIME = 0.45
# 이 시간 안에 뒤쪽 라인을 못 찾으면 정지
REVERSE_EXIT_MAX_TIME = 1.50


# ==========================================
# 3-2. 관제 통신 설정 (Wi-Fi / TCP)
# ==========================================
#
#  관제파이(디바이스) -> 차 : 메시지 1개 = 행동 지침 1개
#    s = 직진 / l = 좌회전 / r = 우회전 / p = 정지 / b = 후진
#
#  메시지 구분
#    줄바꿈(\n) 단위. 줄바꿈 없이 보내도 NET_MSG_IDLE_TIME 동안
#    추가 데이터가 없으면 거기까지를 메시지 하나로 처리.
#
#  메시지 형식 (parse_command 가 아래 형식에서 행동 지침 하나만 뽑음)
#    l                     한 글자
#    cmd:l / cmd=l         키:값  (키: cmd, command, action, dir, direction, signal)
#    {"cmd": "l"}          JSON   (위와 같은 키)
#    left / 좌회전          단어   (CMD_WORDS 참고)
#    한 메시지에 지침이 여러 개면 마지막 것 하나만 사용 (단, p 가 있으면 정지 우선)
#
#  지침을 받은 시점의 차 상태에 따라
#    정지(STOP)          : s/b 바로 출발, l/r 제자리 회전 후 전진
#    교차로 대기(J_HOLD) : 바로 실행
#    주행 중             : 다음 교차로에서 실행하도록 예약 (마지막 지침으로 덮어씀)
#    p                   : 언제든 즉시 정지 (예약도 취소)
#
#  차 -> 관제파이 (한 줄씩)
#    HELLO car ready      접속 직후
#    ACK <지침> <결과>    결과 = EXEC(바로 실행) / QUEUED(예약) / OK(정지)
#                                / REPEAT(방금 실행한 것과 같아서 무시)
#    ACK ? UNKNOWN        메시지에서 지침을 못 찾음
#    EVENT HOLD           교차로에 멈춰 지침 대기 중
#    EVENT EXEC <지침>    예약된 지침을 교차로에서 실행
#    EVENT STOP <이유>    정지함

NET_ENABLE = True

# "server" : 차가 포트를 열고 기다림, 관제파이가 차 IP 로 접속 (기본)
# "client" : 차가 관제파이(NET_SERVER_IP)로 접속
NET_MODE = "server"

NET_LISTEN_HOST = "0.0.0.0"         # server 모드: 모든 네트워크에서 접속 허용
NET_SERVER_IP = "192.168.0.10"      # client 모드: 관제파이 IP
NET_PORT = 9000                     # Freenove 기본 서버(5000/8000)와 겹치지 않게

NET_RECONNECT_INTERVAL = 2.0        # client 모드 재접속 간격 (초)

# 줄바꿈 없이 들어온 데이터를 메시지 하나로 보는 대기 시간 (초)
NET_MSG_IDLE_TIME = 0.05

# 연결이 끊기면 정지 (관제가 죽었을 때 차가 계속 달리지 않도록)
NET_STOP_ON_DISCONNECT = True

# 방금 실행한 지침과 같은 지침이 이 시간 안에 또 오면 무시
#   관제가 같은 신호를 계속 반복해서 보내도
#   (예: 교차로에서 l 실행 직후 l 이 또 옴) 다음 교차로에 잘못 예약되지 않도록
NET_REPEAT_IGNORE_TIME = 1.0

# 주행 중 b 를 받았을 때
#   False : 다음 교차로에서 후진 (다른 지침과 같은 예약 방식)
#   True  : 바로 후진 시작 (전진 라인트레이싱 중일 때만)
NET_BACK_IMMEDIATE = False

CMD_STRAIGHT = "s"
CMD_LEFT = "l"
CMD_RIGHT = "r"
CMD_STOP = "p"
CMD_BACK = "b"

NET_COMMANDS = (CMD_STRAIGHT, CMD_LEFT, CMD_RIGHT, CMD_STOP, CMD_BACK)

# 지침으로 인정하는 단어 (소문자로 비교)
CMD_WORDS = {
    CMD_STRAIGHT: ("s", "straight", "forward", "go", "직진", "전진"),
    CMD_LEFT: ("l", "left", "좌", "좌회전", "왼쪽"),
    CMD_RIGHT: ("r", "right", "우", "우회전", "오른쪽"),
    CMD_STOP: ("p", "stop", "halt", "pause", "정지", "멈춤"),
    CMD_BACK: ("b", "back", "backward", "reverse", "후진"),
}

# 키:값 / JSON 에서 지침이 들어 있는 키
CMD_KEYS = ("cmd", "command", "action", "dir", "direction", "signal")


# ==========================================
# 4. 보조 함수
# ==========================================

def correct_ir(value):

    if not REVERSE_SENSOR:
        return value

    return (
        ((value & 1) << 2)
        | (value & 2)
        | ((value & 4) >> 2)
    )


def classify_ir(value):
    """센서값을 세 가지 상황으로 분류"""

    if value == 2:
        return EV_DRIVE

    if value == 7:
        return EV_JUNCTION

    return EV_STEER


def clamp(value, low, high):
    return max(low, min(high, value))


def limit(value):
    return clamp(value, -FOLLOW_MAX_SPEED, FOLLOW_MAX_SPEED)


def step_towards(current, target, step):

    if current < target:
        return min(current + step, target)

    if current > target:
        return max(current - step, target)

    return current


def direction_from_ir(value):

    if value in (4, 6):
        return -1

    if value in (1, 3):
        return 1

    if value == 2:
        return 0

    return None


# ==========================================
# 4-1. 관제 메시지 파싱
# ==========================================

_WORD_TO_CMD = {
    word: cmd
    for cmd, words in CMD_WORDS.items()
    for word in words
}

_KEY_VALUE_RE = re.compile(
    r"(?:" + "|".join(CMD_KEYS) + r")\s*[:=]\s*[\"']?([0-9a-z가-힣_]+)"
)

_TOKEN_RE = re.compile(r"[0-9a-z가-힣]+")


def _commands_in(text):
    """문자열에 들어 있는 지침들을 순서대로 반환"""

    found = []

    for token in _TOKEN_RE.findall(text):

        if token in _WORD_TO_CMD:
            found.append(_WORD_TO_CMD[token])

        # 줄바꿈 없이 연달아 온 글자 (예: "lr") -> 한 글자씩
        elif all(ch in NET_COMMANDS for ch in token):
            found.extend(token)

    return found


def parse_command(text):
    """
    관제 메시지 하나에서 행동 지침 하나(s/l/r/p/b)를 뽑는다. 못 찾으면 None.
      - JSON / 키:값 형식이면 해당 키의 값만 본다
      - 지침이 여러 개면 마지막 것, 단 p(정지)가 있으면 정지 우선
    """

    msg = text.strip().lower()

    if not msg:
        return None

    candidates = None

    # JSON: {"cmd": "l"}
    if msg.startswith("{"):

        try:
            data = json.loads(msg)
        except ValueError:
            data = None

        if isinstance(data, dict):
            for key in CMD_KEYS:
                if key in data:
                    candidates = _commands_in(str(data[key]).lower())
                    break

    # 키:값: cmd:l / action=left
    if candidates is None:

        match = _KEY_VALUE_RE.search(msg)

        if match:
            candidates = _commands_in(match.group(1))

    # 그 외: 메시지 전체에서 지침 단어 / 글자 찾기
    if candidates is None:
        candidates = _commands_in(msg)

    if not candidates:
        return None

    if CMD_STOP in candidates:
        return CMD_STOP

    return candidates[-1]


# ==========================================
# 4-2. 관제 통신 (별도 스레드)
# ==========================================

class ControlLink:
    """
    관제파이와 TCP 통신.
    받은 메시지는 (원문, 지침) 으로 큐에 넣어 두고, 메인 루프가 매 주기 꺼내서 처리한다.
    (모터 제어는 항상 메인 루프에서만 -> 스레드 충돌 없음)
    """

    def __init__(self):

        self.messages = queue.Queue()
        self.status = queue.Queue()

        self.lock = threading.Lock()
        self.sock = None
        self.server_sock = None
        self.running = True

        self._reset_buffer()

        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    # ---------- 메인 루프에서 호출 ----------

    def poll_messages(self):
        return self._drain(self.messages)

    def poll_status(self):
        return self._drain(self.status)

    def send(self, text):

        with self.lock:

            if self.sock is None:
                return

            try:
                self.sock.sendall((text + "\n").encode("utf-8"))
            except OSError:
                pass

    def close(self):

        self.running = False

        with self.lock:
            for s in (self.sock, self.server_sock):
                if s is not None:
                    try:
                        s.close()
                    except OSError:
                        pass

    # ---------- 통신 스레드 ----------

    @staticmethod
    def _drain(q):

        items = []

        while True:
            try:
                items.append(q.get_nowait())
            except queue.Empty:
                return items

    def _run(self):

        try:
            if NET_MODE == "client":
                self._run_client()
            else:
                self._run_server()
        except Exception:
            traceback.print_exc()
            print("\n[NET] 통신 스레드 종료", flush=True)

    def _run_server(self):

        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((NET_LISTEN_HOST, NET_PORT))
        srv.listen(1)

        self.server_sock = srv

        print(f"\n[NET] 관제 접속 대기 중 (port {NET_PORT})", flush=True)

        conn = None

        while self.running:

            watch = [srv] if conn is None else [srv, conn]

            try:
                readable, _, _ = select.select(
                    watch, [], [], NET_MSG_IDLE_TIME
                )
            except (OSError, ValueError):
                break

            # 새 접속 (관제파이가 재부팅 후 다시 붙는 경우 포함) -> 이전 연결 교체
            if srv in readable:

                try:
                    new_conn, addr = srv.accept()
                except OSError:
                    break

                if conn is not None:
                    self._drop(conn, "replaced")

                conn = new_conn
                self._attach(conn, addr)

            elif conn is not None and conn in readable:

                if not self._receive(conn):
                    self._drop(conn, "closed")
                    conn = None

            self._flush_idle()

        if conn is not None:
            self._drop(conn, "shutdown")

    def _run_client(self):

        while self.running:

            try:
                conn = socket.create_connection(
                    (NET_SERVER_IP, NET_PORT), timeout=3
                )
            except OSError as e:
                print(
                    f"\n[NET] {NET_SERVER_IP}:{NET_PORT} 접속 실패 ({e}),"
                    f" {NET_RECONNECT_INTERVAL}s 후 재시도",
                    flush=True
                )
                self._sleep(NET_RECONNECT_INTERVAL)
                continue

            self._attach(conn, (NET_SERVER_IP, NET_PORT))

            while self.running:

                try:
                    readable, _, _ = select.select(
                        [conn], [], [], NET_MSG_IDLE_TIME
                    )
                except (OSError, ValueError):
                    break

                if readable and not self._receive(conn):
                    break

                self._flush_idle()

            self._drop(conn, "closed")
            self._sleep(NET_RECONNECT_INTERVAL)

    def _attach(self, conn, addr):

        conn.settimeout(None)
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

        # 관제파이 전원이 갑자기 꺼져도 몇 초 안에 끊김을 알 수 있게
        conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        for name, value in (
            ("TCP_KEEPIDLE", 2),
            ("TCP_KEEPINTVL", 1),
            ("TCP_KEEPCNT", 3),
        ):
            if hasattr(socket, name):
                conn.setsockopt(socket.IPPROTO_TCP, getattr(socket, name), value)

        self._reset_buffer()

        with self.lock:
            self.sock = conn

        print(f"\n[NET] 관제 연결됨: {addr[0]}", flush=True)

        self.status.put("CONNECTED")
        self.send("HELLO car ready")

    def _reset_buffer(self):

        # 한글(멀티바이트)이 패킷 경계에서 잘려도 깨지지 않게 점진 디코더 사용
        self.decoder = codecs.getincrementaldecoder("utf-8")(errors="ignore")
        self.buffer = ""
        self.last_data = 0.0

    def _receive(self, conn):
        """False 반환 = 연결 끊김"""

        try:
            data = conn.recv(256)
        except OSError:
            return False

        if not data:
            return False

        self.buffer += self.decoder.decode(data).replace("\r", "\n")
        self.last_data = time.monotonic()

        # 줄바꿈 단위로 메시지 분리
        *lines, self.buffer = self.buffer.split("\n")

        for line in lines:
            self._push_message(line)

        # 줄바꿈 없이 너무 길게 쌓이면 그냥 메시지 하나로 처리
        if len(self.buffer) > 512:
            self._push_message(self.buffer)
            self.buffer = ""

        return True

    def _flush_idle(self):
        """줄바꿈 없이 들어온 데이터: 잠시 추가 데이터가 없으면 메시지 하나로 처리"""

        if (
            self.buffer.strip()
            and time.monotonic() - self.last_data >= NET_MSG_IDLE_TIME
        ):
            self._push_message(self.buffer)
            self.buffer = ""

    def _push_message(self, line):

        text = line.strip()

        if text:
            self.messages.put((text, parse_command(text)))

    def _drop(self, conn, reason):

        with self.lock:
            if self.sock is conn:
                self.sock = None

        try:
            conn.close()
        except OSError:
            pass

        self._reset_buffer()

        print(f"\n[NET] 관제 연결 끊김 ({reason})", flush=True)

        self.status.put("DISCONNECTED")

    def _sleep(self, seconds):

        end = time.monotonic() + seconds

        while self.running and time.monotonic() < end:
            time.sleep(0.1)


# ==========================================
# 5. 차량 클래스
# ==========================================

class Car:

    def __init__(self):

        self.motor = Ordinary_Car()
        self.infrared = Infrared()

        self.state = ST_STOP
        self.action = "INITIAL_STOP"

        self.raw = 0
        self.ir = 0

        # (앞왼, 앞오, 뒤왼, 뒤오)
        self.last_motor = None

        # 현재 조향 정보
        #   line_dir: -1 왼쪽 / 0 중앙 / 1 오른쪽
        self.line_dir = 0
        self.steer_level = LV_NONE

        self.line_lost_since = None

        # 정체(헛돌기) 감지 / 킥
        self.stall_value = None
        self.stall_since = 0.0
        self.kick_until = None
        self.kick_cooldown_until = 0.0

        # 교차로
        self.junction_armed = True
        self.junction_since = None
        self.rearm_since = None

        self.approach_started = 0.0
        self.approach_duration = 0.0

        # 후진
        self.junction_reverse = False   # 후진 중에 교차로를 만났는지
        self.r_exit_crossed = False     # 후진 통과 중 센서가 교차로 가로선을 지났는지

        # 관제 지침
        self.link = None                # ControlLink (main 에서 연결)
        self.pending_cmd = None         # 다음 교차로에서 실행할 예약 지침
        self.last_exec_cmd = None       # 마지막으로 실행한 지침 (반복 수신 무시용)
        self.last_exec_time = -1e9

        # 회전
        self.turn_started = 0.0
        self.turn_duration = 0.0
        self.settle_started = 0.0

        # 교차로 탈출
        self.exit_started = 0.0
        self.exit_duration = 0.0
        self.exit_speed = 0

        self.exit_after_turn = False
        self.exit_line_since = None
        self.exit_last_direction = None

        self.last_print = 0.0

        self.stop_motor()

    # ======================================
    # 6. 상태 전이
    # ======================================

    def set_state(self, new_state):

        if new_state == self.state:
            return

        print(
            f"\n[STATE] {self.state} -> {new_state}",
            flush=True
        )

        self.state = new_state

    # ======================================
    # 7. 모터 출력
    # ======================================
    #
    # Freenove Ordinary_Car.set_motor_model(d1, d2, d3, d4)
    #   d1 = 왼쪽 앞, d2 = 왼쪽 뒤, d3 = 오른쪽 앞, d4 = 오른쪽 뒤

    def move(self, front_left, front_right, rear_left, rear_right):

        command = (
            int(round(front_left)),
            int(round(front_right)),
            int(round(rear_left)),
            int(round(rear_right)),
        )

        if command == self.last_motor:
            return

        fl, fr, rl, rr = command

        self.motor.set_motor_model(fl, rl, fr, rr)

        self.last_motor = command

    def move_sides(self, left, right):
        """좌/우 측면 단위 출력 (교차로 회전, 탈출용)"""

        self.move(left, right, left, right)

    def stop_motor(self):

        self.move(0, 0, 0, 0)

    def drive_wheels(
        self,
        front_left,
        front_right,
        rear_left,
        rear_right,
        rear_floor=0
    ):
        """
        라인트레이싱용 출력 (4바퀴 개별).
        앞/뒤 각각 다른 변화량 제한 적용.
        rear_floor > 0 이면 변화량 제한 중에도 뒷바퀴가 그 값 아래로 내려가지 않음.
        """

        target = (
            limit(front_left),
            limit(front_right),
            limit(rear_left),
            limit(rear_right),
        )

        old = self.last_motor or (0, 0, 0, 0)

        steps = (
            FRONT_SLEW_STEP,
            FRONT_SLEW_STEP,
            REAR_SLEW_STEP,
            REAR_SLEW_STEP,
        )

        fl, fr, rl, rr = (
            step_towards(o, t, s)
            for o, t, s in zip(old, target, steps)
        )

        if rear_floor > 0:
            rl = max(rl, rear_floor)
            rr = max(rr, rear_floor)

        self.move(fl, fr, rl, rr)

    @staticmethod
    def map_sides(direction, profile):
        """
        (앞in, 앞out, 뒤in, 뒤out) -> (앞왼, 앞오, 뒤왼, 뒤오)
        direction < 0 : 좌회전 (안쪽 = 왼쪽)
        direction > 0 : 우회전 (안쪽 = 오른쪽)
        """

        f_in, f_out, r_in, r_out = profile

        if direction < 0:
            return f_in, f_out, r_in, r_out

        return f_out, f_in, r_out, r_in

    def apply_steer(self, direction, level):
        """방향 / 조향 단계 -> 실제 바퀴 출력"""

        # 중앙 (조향 없음)
        if direction == 0 or level == LV_NONE:

            if level == LV_SEARCH:
                speed = SEARCH_FORWARD_SPEED
            else:
                speed = FORWARD_SPEED

            self.drive_wheels(
                speed, speed, speed, speed,
                rear_floor=REAR_MIN_SPEED
            )
            return

        f_in, f_out, r_in, r_out = STEER_PROFILE[level]

        # 안전 하한 적용
        f_in = max(f_in, FRONT_INNER_MIN)
        r_in = max(r_in, REAR_MIN_SPEED)
        r_out = max(r_out, REAR_MIN_SPEED)

        fl, fr, rl, rr = self.map_sides(
            direction,
            (f_in, f_out, r_in, r_out)
        )

        self.drive_wheels(
            fl, fr, rl, rr,
            rear_floor=REAR_MIN_SPEED
        )

    # --------------------------------------
    # 정체(헛돌기) 탈출 킥
    # --------------------------------------

    def reset_stall(self):

        self.stall_value = None
        self.kick_until = None

    def run_kick(self, value, now):
        """
        True 반환 시 이번 주기는 킥 출력으로 처리됨.
        같은 조향 센서값이 STALL_DETECT_TIME 이상 지속되면
        차가 헛돌며 멈춘 것으로 보고 짧게 밀어준다.
        """

        if not KICK_ENABLE:
            return False

        # 킥 진행 중
        if self.kick_until is not None:

            if now < self.kick_until:
                return True

            # 킥 종료
            self.kick_until = None
            self.kick_cooldown_until = now + KICK_COOLDOWN
            self.stall_since = now
            return False

        # 센서값이 바뀌었으면 차가 움직이고 있다고 판단
        if value != self.stall_value:

            self.stall_value = value
            self.stall_since = now
            return False

        if now < self.kick_cooldown_until:
            return False

        if now - self.stall_since < STALL_DETECT_TIME:
            return False

        # 킥 시작 (변화량 제한 없이 즉시 출력)
        if self.line_dir == 0:

            speed = KICK_PROFILE[1]
            self.move(speed, speed, speed, speed)
            self.action = "KICK_FORWARD"

        else:

            self.move(*self.map_sides(self.line_dir, KICK_PROFILE))
            side = "LEFT" if self.line_dir < 0 else "RIGHT"
            self.action = f"KICK_{side}"

        self.kick_until = now + KICK_TIME

        print(f"\n[STALL -> {self.action}]", flush=True)

        return True

    # ======================================
    # 8. 전체 정지
    # ======================================

    def stop_all(self, reason="MANUAL_STOP"):

        self.stop_motor()

        self.set_state(ST_STOP)
        self.action = reason

        self.line_lost_since = None
        self.junction_since = None
        self.rearm_since = None

        self.exit_line_since = None
        self.exit_last_direction = None

        self.junction_reverse = False
        self.r_exit_crossed = False

        self.pending_cmd = None

        print(
            "\n[STOP]",
            reason,
            flush=True
        )

        self.emit(f"STOP {reason}")

    # ======================================
    # 9. 라인트레이싱 시작
    # ======================================

    def start_follow(self, keep_direction=False):

        self.line_lost_since = None
        self.junction_since = None

        self.reset_stall()

        if not keep_direction:
            self.line_dir = 0
            self.steer_level = LV_NONE

        self.action = "FOLLOW_START"
        self.set_state(ST_DRIVE)

    # ======================================
    # 10. 교차로 재인식
    # ======================================

    def update_rearm(self, value, now):

        if self.junction_armed:
            return

        if value in (1, 2, 3, 4, 5, 6):

            if self.rearm_since is None:

                self.rearm_since = now

            elif (
                now - self.rearm_since
                >= JUNCTION_REARM_TIME
            ):

                self.junction_armed = True
                self.rearm_since = None

                print("\n[JUNCTION READY]")

        else:

            self.rearm_since = None

    # ======================================
    # 11. 라인트레이싱 상태 머신 (DRIVE / STEER)
    # ======================================

    def follow_step(self, value, now):

        self.update_rearm(value, now)

        event = classify_ir(value)

        # ---------- IR == 7 : 교차로 ----------
        if event == EV_JUNCTION:

            if self.junction_armed:
                self.enter_junction(now)
                return

            # 방금 처리한 교차로 위 -> 직진 통과
            self.set_state(ST_DRIVE)
            self.drive_step("PASS_JUNCTION")
            return

        # ---------- IR == 2 : 정상 직진 ----------
        if event == EV_DRIVE:

            self.set_state(ST_DRIVE)
            self.drive_step("FORWARD")
            return

        # ---------- 그 외 : 조향 ----------
        self.set_state(ST_STEER)
        self.steer_step(value, now)

    # --------------------------------------
    # DRIVE
    # --------------------------------------

    def drive_step(self, action):

        if self.line_lost_since is not None:
            print("\n[LINE RECOVERED]")

        self.line_lost_since = None

        self.line_dir = 0
        self.steer_level = LV_NONE

        self.reset_stall()

        self.action = action

        self.drive_wheels(
            FORWARD_SPEED,
            FORWARD_SPEED,
            FORWARD_SPEED,
            FORWARD_SPEED
        )

    # --------------------------------------
    # STEER (뒷바퀴 최소 출력 유지 + 앞바퀴/바깥쪽 뒷바퀴 조향)
    # --------------------------------------

    def steer_step(self, value, now):

        # 정체 감지 시 짧게 밀어주기
        if self.run_kick(value, now):
            return

        # IR=0 : 라인 놓침
        if value == 0:
            self.handle_line_lost(now)
            return

        if self.line_lost_since is not None:
            print("\n[LINE RECOVERED]")

        self.line_lost_since = None

        if value in STEER_TABLE:

            self.line_dir, self.steer_level = (
                STEER_TABLE[value]
            )

            side = "LEFT" if self.line_dir < 0 else "RIGHT"
            self.action = f"STEER_{self.steer_level}_{side}"

        else:

            # IR=5 (101) 등 판단 불가 -> 이전 조향 유지
            self.action = "KEEP_PREVIOUS"

        self.apply_steer(self.line_dir, self.steer_level)

    def handle_line_lost(self, now):

        if self.line_lost_since is None:

            self.line_lost_since = now
            print("\n[LINE LOST]")

        elapsed = now - self.line_lost_since

        # 1단계: 짧은 공백 -> 이전 조향 그대로
        if elapsed < LINE_GAP_HOLD_TIME:

            self.action = "GAP_HOLD"
            self.apply_steer(self.line_dir, self.steer_level)
            return

        # 2단계: 마지막 방향으로 계속 탐색 (자동 정지 없음)
        if self.line_dir < 0:
            self.action = "SEARCH_LEFT"
        elif self.line_dir > 0:
            self.action = "SEARCH_RIGHT"
        else:
            self.action = "SEARCH_FORWARD"

        self.steer_level = LV_SEARCH
        self.apply_steer(self.line_dir, LV_SEARCH)

    # ======================================
    # 12. 교차로 진입 / 확인
    # ======================================

    def enter_junction(self, now, reverse=False):

        self.stop_motor()

        self.line_lost_since = None
        self.junction_since = now

        # 후진 중에 만난 교차로인지 기억 (위치 맞춤 / 오인식 복귀 방향에 사용)
        self.junction_reverse = reverse

        self.action = "VERIFY_JUNCTION"
        self.set_state(ST_J_VERIFY)

        if reverse:
            print("\n[JUNCTION CHECK] (REVERSE)")
        else:
            print("\n[JUNCTION CHECK]")

    def verify_junction(self, value, now):

        self.stop_motor()

        if value == 7:

            if (
                now - self.junction_since
                >= JUNCTION_CONFIRM_TIME
            ):

                self.junction_armed = False
                self.rearm_since = None
                self.junction_since = None

                print("\n[JUNCTION CONFIRMED]")

                self.start_approach()

            return

        # 교차로 오인식 -> 라인트레이싱 복귀
        self.junction_since = None

        print("\n[FALSE JUNCTION]")

        # 원래 가던 방향으로 복귀
        if self.junction_reverse:
            self.start_reverse()
            self.reverse_step(value, now)
        else:
            self.start_follow()
            self.follow_step(value, now)

    # ======================================
    # 13. 교차로 진입 전진 (위치 맞춤)
    # ======================================
    #
    #  전진 도착: 센서가 교차로를 본 시점에 차 중심은 아직 교차로 앞
    #             -> 전진해서 차 중심을 교차로 위로
    #  후진 도착: 센서가 교차로를 본 시점에 차 중심은 이미 교차로를 지남
    #             -> 역시 '전진'해서 차 중심을 교차로 위로 되돌림
    #  두 경우 모두 센서가 교차로를 보는 차 위치는 같으므로 전진 거리도 같음

    def start_approach(self):

        self.set_state(ST_J_APPROACH)

        self.approach_started = time.monotonic()

        if self.junction_reverse:
            self.approach_duration = REVERSE_JUNCTION_APPROACH_TIME
            self.action = "R_JUNCTION_APPROACH"
        else:
            self.approach_duration = JUNCTION_APPROACH_TIME
            self.action = "JUNCTION_APPROACH"

        if self.approach_duration <= 0:
            return

        self.move_sides(
            JUNCTION_APPROACH_SPEED,
            JUNCTION_APPROACH_SPEED
        )

    def approach_step(self, now):

        if (
            now - self.approach_started
            < self.approach_duration
        ):
            return

        self.stop_motor()

        self.action = "JUNCTION_STOP"
        self.set_state(ST_J_HOLD)

        # 관제에서 미리 받아 둔 지침이 있으면 바로 실행
        if self.pending_cmd is not None:

            cmd = self.pending_cmd
            self.pending_cmd = None

            print(f"\n[NET] 예약 지침 실행: {cmd}", flush=True)
            self.emit(f"EXEC {cmd}")

            self.mark_executed(cmd, now)
            self.run_junction_command(cmd)
            return

        print("w=STRAIGHT x=REVERSE a=LEFT d=RIGHT")
        self.emit("HOLD")

    # ======================================
    # 14. 교차로 좌우회전
    # ======================================

    def start_turn(self, direction):

        self.turn_started = time.monotonic()

        if direction == "LEFT":

            self.turn_duration = LEFT_90_TIME

            left = -JUNCTION_TURN_SPEED
            right = JUNCTION_TURN_SPEED

        else:

            self.turn_duration = RIGHT_90_TIME

            left = JUNCTION_TURN_SPEED
            right = -JUNCTION_TURN_SPEED

        left += JUNCTION_TURN_FORWARD_BIAS
        right += JUNCTION_TURN_FORWARD_BIAS

        self.action = "TURN_" + direction
        self.set_state(ST_J_TURN)

        self.move_sides(left, right)

    def turn_step(self, now):

        if (
            now - self.turn_started
            < self.turn_duration
        ):
            return

        self.stop_motor()

        self.action = "TURN_FINISHED"
        self.set_state(ST_J_SETTLE)

        self.settle_started = now

    # ======================================
    # 15. 회전 후 안정화
    # ======================================

    def settle_step(self, now):

        self.stop_motor()

        if (
            now - self.settle_started
            >= TURN_SETTLE_TIME
        ):

            self.start_exit(after_turn=True)

    # ======================================
    # 16. 교차로 탈출 시작
    # ======================================

    def start_exit(self, after_turn=False):

        self.exit_after_turn = after_turn
        self.exit_started = time.monotonic()

        if after_turn:

            self.exit_duration = TURN_EXIT_TIME
            self.exit_speed = TURN_EXIT_SPEED

            self.action = "TURN_EXIT_FORWARD"

        else:

            self.exit_duration = STRAIGHT_EXIT_TIME
            self.exit_speed = FORWARD_SPEED

            self.action = "STRAIGHT_EXIT"

        self.exit_line_since = None
        self.exit_last_direction = None

        self.set_state(ST_J_EXIT)

        # 같은 교차로 재감지 방지
        self.junction_armed = False
        self.rearm_since = None

        self.move_sides(
            self.exit_speed,
            self.exit_speed
        )

    # ======================================
    # 17. 교차로 탈출 중 센서 처리
    # ======================================

    def exit_step(self, value, now):

        elapsed = now - self.exit_started

        # 교차로 내부
        if value == 7:

            self.exit_line_since = None

        # 라인 감지
        elif value in (1, 2, 3, 4, 5, 6):

            observed_direction = direction_from_ir(value)

            if observed_direction is not None:
                self.exit_last_direction = observed_direction

            if elapsed >= EXIT_MIN_FORWARD_TIME:

                if self.exit_line_since is None:

                    self.exit_line_since = now

                elif (
                    now - self.exit_line_since
                    >= EXIT_LINE_CONFIRM_TIME
                ):

                    self.complete_exit(value, now)
                    return

            else:

                self.exit_line_since = None

        else:

            self.exit_line_since = None

        # 기본 직진
        if elapsed < self.exit_duration:
            return

        # 추가 탐색
        if elapsed < (
            self.exit_duration
            + EXIT_EXTRA_SEARCH_TIME
        ):

            self.move_sides(
                EXIT_SEARCH_SPEED,
                EXIT_SEARCH_SPEED
            )

            self.action = "EXIT_SEARCH_LINE"
            return

        # 시간 초과 -> 정지하지 않고 라인트레이싱으로 전환
        print(
            "\n[EXIT TIMEOUT -> CONTINUOUS SEARCH]",
            flush=True
        )

        if self.exit_last_direction is not None:
            self.line_dir = self.exit_last_direction
        else:
            self.line_dir = 0

        self.steer_level = (
            LV_SEARCH if self.line_dir != 0 else LV_NONE
        )

        self.start_follow(keep_direction=True)
        self.follow_step(value, now)

    # ======================================
    # 18. 교차로 탈출 성공
    # ======================================

    def complete_exit(self, value, now):

        print(
            "\n[EXIT LINE FOUND]",
            value
        )

        self.junction_armed = False
        self.rearm_since = None

        self.start_follow()
        self.follow_step(value, now)

    # ======================================
    # 18-1. 후진 라인트레이싱 (R_DRIVE / R_STEER)
    # ======================================

    def start_reverse(self):

        self.line_lost_since = None
        self.junction_since = None

        self.reset_stall()

        self.line_dir = 0
        self.steer_level = LV_NONE

        self.action = "REVERSE_START"
        self.set_state(ST_R_DRIVE)

    def apply_reverse_steer(self, direction, level):
        """
        방향 / 조향 단계 -> 후진 출력 (모두 음수)
        direction < 0 : 라인이 왼쪽  -> 왼쪽 바퀴를 더 빠르게 후진 (앞부분이 왼쪽으로)
        direction > 0 : 라인이 오른쪽 -> 오른쪽 바퀴를 더 빠르게 후진
        """

        if direction == 0 or level not in REVERSE_STEER_PROFILE:

            speed = -REVERSE_SPEED
            self.drive_wheels(speed, speed, speed, speed)
            return

        f_line, f_opp, r_line, r_opp = REVERSE_STEER_PROFILE[level]

        if direction < 0:
            fl, fr, rl, rr = -f_line, -f_opp, -r_line, -r_opp
        else:
            fl, fr, rl, rr = -f_opp, -f_line, -r_opp, -r_line

        self.drive_wheels(fl, fr, rl, rr)

    def reverse_step(self, value, now):

        self.update_rearm(value, now)

        # ---------- IR == 7 : 교차로 ----------
        if value == 7:

            if self.junction_armed:
                self.enter_junction(now, reverse=True)
                return

            # 방금 처리한 교차로 위 -> 후진 직진 통과
            self.set_state(ST_R_DRIVE)
            self.line_dir = 0
            self.steer_level = LV_NONE
            self.action = "R_PASS_JUNCTION"
            self.apply_reverse_steer(0, LV_NONE)
            return

        # ---------- IR == 0 : 라인 놓침 ----------
        if value == 0:

            if self.line_lost_since is None:
                self.line_lost_since = now
                print("\n[REVERSE LINE LOST]")

            if now - self.line_lost_since >= REVERSE_LOST_STOP_TIME:
                self.stop_all("REVERSE_LINE_LOST")
                return

            # 짧은 공백 -> 직전 출력 유지
            self.set_state(ST_R_STEER)
            self.action = "R_GAP_HOLD"
            self.apply_reverse_steer(self.line_dir, self.steer_level)
            return

        if self.line_lost_since is not None:
            print("\n[REVERSE LINE RECOVERED]")

        self.line_lost_since = None

        # ---------- IR == 2 : 후진 직진 ----------
        if value == 2:

            self.set_state(ST_R_DRIVE)
            self.line_dir = 0
            self.steer_level = LV_NONE
            self.action = "R_STRAIGHT"
            self.apply_reverse_steer(0, LV_NONE)
            return

        # ---------- 그 외 : 후진 조향 ----------
        self.set_state(ST_R_STEER)

        if value in STEER_TABLE:

            self.line_dir, self.steer_level = STEER_TABLE[value]

            side = "LEFT" if self.line_dir < 0 else "RIGHT"
            self.action = f"R_STEER_{self.steer_level}_{side}"

        else:

            # IR=5 (101) 등 판단 불가 -> 이전 조향 유지
            self.action = "R_KEEP_PREVIOUS"

        self.apply_reverse_steer(self.line_dir, self.steer_level)

    # ======================================
    # 18-2. 교차로 대기 -> 후진 직진 통과 (x)
    # ======================================

    def start_reverse_exit(self):

        self.exit_started = time.monotonic()
        self.exit_line_since = None
        self.r_exit_crossed = False

        self.line_dir = 0
        self.steer_level = LV_NONE

        # 센서가 교차로 가로선을 지나가는 동안 같은 교차로 재감지 방지
        self.junction_armed = False
        self.rearm_since = None

        self.action = "REVERSE_EXIT"
        self.set_state(ST_R_EXIT)

        self.move_sides(-REVERSE_SPEED, -REVERSE_SPEED)

    def reverse_exit_step(self, value, now):

        elapsed = now - self.exit_started

        if value == 7:

            # 센서가 교차로 가로선 위
            self.r_exit_crossed = True
            self.exit_line_since = None

        elif value in (1, 2, 3, 4, 5, 6):

            # 가로선을 지났거나 최소 시간이 지난 뒤 보이는 라인만 '뒤쪽 라인'으로 인정
            if self.r_exit_crossed or elapsed >= REVERSE_EXIT_MIN_TIME:

                if self.exit_line_since is None:

                    self.exit_line_since = now

                elif (
                    now - self.exit_line_since
                    >= EXIT_LINE_CONFIRM_TIME
                ):

                    print("\n[REVERSE EXIT LINE FOUND]", value)

                    # 교차로 재무장은 라인 위를 잠시 후진한 뒤 update_rearm 이 처리
                    self.start_reverse()
                    self.reverse_step(value, now)
                    return

        else:

            self.exit_line_since = None

        if elapsed >= REVERSE_EXIT_MAX_TIME:
            self.stop_all("REVERSE_EXIT_NO_LINE")

    # ======================================
    # 18-3. 관제 지침 처리
    # ======================================

    def emit(self, text):
        """관제파이로 이벤트 알림 (연결 안 되어 있으면 무시)"""

        if self.link is not None:
            self.link.send("EVENT " + text)

    def mark_executed(self, cmd, now):

        self.last_exec_cmd = cmd
        self.last_exec_time = now

    def run_junction_command(self, cmd):
        """교차로 대기(J_HOLD) 상태에서 지침 실행 - 키보드 w/x/a/d 와 동일"""

        if cmd == CMD_STRAIGHT:
            self.start_exit(after_turn=False)

        elif cmd == CMD_BACK:
            self.start_reverse_exit()

        elif cmd == CMD_LEFT:
            self.start_turn("LEFT")

        elif cmd == CMD_RIGHT:
            self.start_turn("RIGHT")

    def handle_command(self, cmd, now):
        """
        관제 지침 처리.
        반환값은 관제파이로 보내는 결과 (EXEC / QUEUED / OK / REPEAT / UNKNOWN)
        """

        if cmd not in NET_COMMANDS:
            return "UNKNOWN"

        # p : 언제든 즉시 정지 + 예약 취소
        if cmd == CMD_STOP:

            self.pending_cmd = None
            self.last_exec_cmd = None

            if self.state != ST_STOP:
                self.stop_all("NET_STOP")

            return "OK"

        # 방금 실행한 지침이 반복해서 들어옴 -> 무시
        if (
            cmd == self.last_exec_cmd
            and now - self.last_exec_time < NET_REPEAT_IGNORE_TIME
        ):
            return "REPEAT"

        # 교차로 대기 중 -> 바로 실행
        if self.state == ST_J_HOLD:

            self.mark_executed(cmd, now)
            self.run_junction_command(cmd)
            return "EXEC"

        # 정지 상태 -> 바로 출발
        if self.state == ST_STOP:

            self.junction_armed = True
            self.rearm_since = None

            if cmd == CMD_STRAIGHT:
                self.start_follow()

            elif cmd == CMD_BACK:
                self.start_reverse()

            elif cmd == CMD_LEFT:
                self.start_turn("LEFT")

            else:
                self.start_turn("RIGHT")

            self.mark_executed(cmd, now)
            return "EXEC"

        # 전진 주행 중 b -> 바로 후진 (옵션)
        if (
            cmd == CMD_BACK
            and NET_BACK_IMMEDIATE
            and self.state in FOLLOW_STATES
        ):

            self.start_reverse()
            self.mark_executed(cmd, now)
            return "EXEC"

        # 주행 중 -> 다음 교차로에서 실행하도록 예약
        self.pending_cmd = cmd
        return "QUEUED"

    # ======================================
    # 19. 키보드 제어
    # ======================================

    def handle_key(self, key):

        key = key.lower()

        # 종료
        if key == "q":

            self.stop_motor()
            return False

        # 언제든 즉시 정지
        if key == "s":

            self.stop_all("MANUAL_STOP")
            return True

        # 정지 상태에서 시작 (IR=0이어도 허용)
        if self.state == ST_STOP:

            if key == "w":

                self.junction_armed = True
                self.rearm_since = None

                self.start_follow()

                if self.ir == 0:
                    print("\n[START WITH IR=0]", flush=True)

                elif self.ir == 7:
                    print("\n[START ON JUNCTION]", flush=True)

            elif key == "x":

                self.junction_armed = True
                self.rearm_since = None

                self.start_reverse()

                if self.ir == 0:
                    print("\n[REVERSE START WITH IR=0]", flush=True)

                elif self.ir == 7:
                    print("\n[REVERSE START ON JUNCTION]", flush=True)

            return True

        # 교차로 대기 상태
        if self.state == ST_J_HOLD:

            if key == "w":
                self.start_exit(after_turn=False)

            elif key == "x":
                self.start_reverse_exit()

            elif key == "a":
                self.start_turn("LEFT")

            elif key == "d":
                self.start_turn("RIGHT")

            return True

        return True

    # ======================================
    # 20. 상태 로그
    # ======================================

    def print_status(self, now):

        if (
            now - self.last_print
            < PRINT_INTERVAL
        ):
            return

        if self.last_motor is None:
            motor_text = "None"
        else:
            fl, fr, rl, rr = self.last_motor
            motor_text = f"F({fl},{fr}) R({rl},{rr})"

        print(
            f"RAW={self.raw} | "
            f"IR={self.ir} | "
            f"STATE={self.state:<10} | "
            f"ACTION={self.action:<20} | "
            f"DIR={self.line_dir:>2} | "
            f"MOTOR={motor_text}",
            flush=True
        )

        self.last_print = now

    # ======================================
    # 21. 종료
    # ======================================

    def close(self):

        self.stop_motor()

        if hasattr(self.motor, "close"):
            self.motor.close()

        if hasattr(self.infrared, "close"):
            self.infrared.close()


# ==========================================
# 22. 메인 실행
# ==========================================

def main():

    car = None
    link = None
    fd = None
    old_settings = None

    try:

        car = Car()

        if NET_ENABLE:
            link = ControlLink()
            car.link = link

        if sys.stdin.isatty():

            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)

            tty.setcbreak(fd)

        print("====================================")
        print(" FNK0043 STATE MACHINE FOLLOW")
        print("====================================")
        print("Forward (IR=2):", FORWARD_SPEED)
        print("Steer profile (Fin,Fout,Rin,Rout):")
        for lv, prof in STEER_PROFILE.items():
            print(f"  {lv:<7}", prof)
        print("Rear min (steer):", REAR_MIN_SPEED)
        print("Front inner min:", FRONT_INNER_MIN)
        print("Kick:", KICK_ENABLE, KICK_PROFILE,
              "after", STALL_DETECT_TIME, "s")
        print("Approach:", JUNCTION_APPROACH_TIME)
        print("Left turn:", LEFT_90_TIME)
        print("Right turn:", RIGHT_90_TIME)
        print("Turn exit:", TURN_EXIT_TIME)
        print("Reverse:", REVERSE_SPEED,
              "| steer:", REVERSE_STEER_PROFILE)
        print("Reverse approach:", REVERSE_JUNCTION_APPROACH_TIME,
              "| lost stop:", REVERSE_LOST_STOP_TIME)
        print("====================================")
        print("w=START / STRAIGHT")
        print("x=REVERSE")
        print("a=LEFT")
        print("d=RIGHT")
        print("s=STOP")
        print("q=QUIT")
        print("====================================")
        if NET_ENABLE:
            target = (
                f"{NET_SERVER_IP}:{NET_PORT} 로 접속"
                if NET_MODE == "client"
                else f"port {NET_PORT} 에서 대기"
            )
            print(f"관제 통신: {NET_MODE} ({target})")
            print("관제 지침: s=직진 l=좌 r=우 p=정지 b=후진")
            print("====================================")

        running = True

        while running:

            now = time.monotonic()

            # 센서 읽기
            car.raw = car.infrared.read_all_infrared()
            car.ir = correct_ir(car.raw)

            # 키보드 입력
            if fd is not None:

                readable, _, _ = select.select(
                    [sys.stdin], [], [], 0
                )

                if readable:

                    key = sys.stdin.read(1)

                    running = car.handle_key(key)

                    if not running:
                        break

            # 관제 지침
            if link is not None:

                for status in link.poll_status():

                    if (
                        status == "DISCONNECTED"
                        and NET_STOP_ON_DISCONNECT
                        and car.state != ST_STOP
                    ):
                        car.stop_all("NET_DISCONNECTED")

                for raw, cmd in link.poll_messages():

                    if cmd is None:

                        print(f"\n[NET] 해석 불가: {raw!r}", flush=True)
                        link.send("ACK ? UNKNOWN")
                        continue

                    result = car.handle_command(cmd, now)

                    print(
                        f"\n[NET] {raw!r} -> {cmd} -> {result}"
                        f" (state={car.state})",
                        flush=True
                    )

                    link.send(f"ACK {cmd} {result}")

            # 상태별 실행
            state = car.state

            if state in FOLLOW_STATES:
                car.follow_step(car.ir, now)

            elif state == ST_J_VERIFY:
                car.verify_junction(car.ir, now)

            elif state == ST_J_APPROACH:
                car.approach_step(now)

            elif state == ST_J_TURN:
                car.turn_step(now)

            elif state == ST_J_SETTLE:
                car.settle_step(now)

            elif state == ST_J_EXIT:
                car.exit_step(car.ir, now)

            elif state in REVERSE_STATES:
                car.reverse_step(car.ir, now)

            elif state == ST_R_EXIT:
                car.reverse_exit_step(car.ir, now)

            # STOP / J_HOLD 는 정지 유지

            car.print_status(now)

            time.sleep(SENSOR_INTERVAL)

    except KeyboardInterrupt:

        print("\n[INTERRUPTED]")

    except Exception:

        traceback.print_exc()

    finally:

        if car is not None:
            car.close()

        if link is not None:
            link.close()

        if (
            fd is not None
            and old_settings is not None
        ):

            termios.tcsetattr(
                fd,
                termios.TCSADRAIN,
                old_settings
            )

        print("\n[MOTORS STOPPED]")


if __name__ == "__main__":
    main()
