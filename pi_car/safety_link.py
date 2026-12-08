"""
모듈이름: safety_link.py
역할: 파이카 보드에서 상시 실행되는 전방 감시 프로세스(live_cam.py: 카메라 + ONNX + 웹)와
      주행 프로세스(car_control_mqtt.py)를 보드 내부 로컬 소켓(AF_UNIX)으로 연결합니다.
      - 감시 -> 주행: 디바운싱된 전방 침입 여부와 마지막 추론 시각 (약 20Hz)
      - 주행 -> 감시: 구동 방향("F" / "B", 화면의 후진 우회 표시용)
      주행 측(RemoteSafety)은 감시 결과가 SAFETY_STALE_TIMEOUT(1초) 넘게 갱신되지 않으면
      (감시 프로세스 꺼짐·멈춤·카메라 정지) 전방 장애물과 같이 취급해 전진을 막습니다 (안전 우선).
      후진("B") 중에는 침입·끊김과 상관없이 막지 않습니다.
주요구성:
    - DEFAULT_SAFETY_ADDRESS / SAFETY_AUTHKEY / SAFETY_STALE_TIMEOUT (상수)
    - SafetyLinkServer (클래스): 감시 프로세스 측 서버 (상태 송신, 구동 방향 수신)
    - RemoteSafety (클래스): 주행 프로세스 측 클라이언트 (should_stop_motor / set_drive_mode, 자동 재접속)
연동모듈:
    - live_cam.py (SafetyLinkServer), car_control_mqtt.py (RemoteSafety -> Car.safety)
"""

import logging
from multiprocessing.connection import Client, Listener
import os
import socket
import threading
import time

log = logging.getLogger("safety_link")

DEFAULT_SAFETY_ADDRESS = "/tmp/agv_picar_safety.sock"
SAFETY_AUTHKEY = b"agv-picar-safety"
SAFETY_STALE_TIMEOUT = 1.0


def _hard_close(conn):
    """
    함수이름: _hard_close
    기능: 다른 스레드가 recv()로 대기 중인 연결도 확실히 끊기도록 소켓을 shutdown한 뒤 닫습니다
          (close()만 하면 상대편이 종료를 알아채지 못할 수 있음).
    인자:
        conn (Connection): 닫을 연결
    리턴값:
        None: 반환값 없음
    """
    try:
        dup = socket.socket(fileno=os.dup(conn.fileno()))
        try:
            dup.shutdown(socket.SHUT_RDWR)
        finally:
            dup.close()
    except (OSError, ValueError):
        pass
    try:
        conn.close()
    except OSError:
        pass


class SafetyLinkServer:
    """
    클래스이름: SafetyLinkServer
    기능: 전방 감시 프로세스에서 로컬 소켓을 열고 주행 프로세스 1개의 접속을 받아 감시 상태를 보내고,
          주행 프로세스가 알려 주는 구동 방향을 콜백으로 넘깁니다. 한 번에 주행 프로세스 1개만 받습니다.
    주요속성:
        address (str): 로컬 소켓 경로
        on_drive_mode (callable | None): 구동 방향 수신 시 호출할 함수 (예: SafetyController.set_drive_mode)
        _conn (Connection | None): 현재 주행 프로세스 연결
    """

    def __init__(self, on_drive_mode=None, address=DEFAULT_SAFETY_ADDRESS, authkey=SAFETY_AUTHKEY):
        """
        함수이름: __init__
        기능: 서버 설정을 보관합니다 (start에서 소켓을 엽니다).
        인자:
            on_drive_mode (callable | None): 구동 방향 수신 콜백
            address (str): 로컬 소켓 경로
            authkey (bytes): 접속 인증 키
        리턴값:
            None: 반환값 없음
        """
        self.address = address
        self.on_drive_mode = on_drive_mode
        self._authkey = authkey
        self._listener = None
        self._conn = None
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._running = False

    @property
    def client_connected(self):
        """
        함수이름: client_connected
        기능: 주행 프로세스가 접속해 있는지 반환합니다.
        인자: 없음
        리턴값:
            bool: 접속 중이면 True
        """
        with self._lock:
            return self._conn is not None

    def start(self):
        """
        함수이름: start
        기능: 남은 소켓 파일을 지우고 리스너를 연 뒤 접속 대기 스레드를 시작합니다.
        인자: 없음
        리턴값:
            None: 반환값 없음
        """
        if os.path.exists(self.address):
            os.unlink(self.address)
        self._listener = Listener(self.address, family="AF_UNIX", authkey=self._authkey)
        self._running = True
        threading.Thread(target=self._accept_loop, name="safety-link-accept", daemon=True).start()
        log.info("[SAFETY-LINK] 주행 프로세스 접속 대기: %s", self.address)

    def _accept_loop(self):
        """
        함수이름: _accept_loop
        기능: 주행 프로세스 접속을 받아 수신 스레드를 시작합니다. 이미 접속한 주행 프로세스가 있으면 새 접속은 거절합니다 (두 주행 프로세스 동시 실행 방지) (스레드 본체).
        인자: 없음
        리턴값:
            None: 반환값 없음
        """
        while self._running and self._listener is not None:
            try:
                conn = self._listener.accept()
            except Exception as exc:
                if self._running:
                    log.warning("[SAFETY-LINK] 접속 수락 실패: %s", exc)
                    time.sleep(0.5)
                continue
            with self._lock:
                busy = self._conn is not None
                if not busy:
                    self._conn = conn
            if busy:
                log.warning("[SAFETY-LINK] 이미 주행 프로세스가 접속 중 -> 새 접속 거절 (주행 프로세스가 두 개 실행 중인지 확인)")
                _hard_close(conn)
                continue
            log.info("[SAFETY-LINK] 주행 프로세스 접속")
            threading.Thread(target=self._recv_loop, args=(conn,), name="safety-link-recv", daemon=True).start()

    def _recv_loop(self, conn):
        """
        함수이름: _recv_loop
        기능: 주행 프로세스가 보내는 구동 방향을 받아 콜백으로 넘깁니다 (스레드 본체).
        인자:
            conn (Connection): 주행 프로세스 연결
        리턴값:
            None: 반환값 없음
        """
        try:
            while True:
                msg = conn.recv()
                if isinstance(msg, dict) and msg.get("type") == "drive_mode" and self.on_drive_mode:
                    self.on_drive_mode(str(msg.get("mode", "F")))
        except (EOFError, OSError, TypeError):
            pass
        with self._lock:
            current = self._conn is conn
            if current:
                self._conn = None
        _hard_close(conn)
        if current:
            log.info("[SAFETY-LINK] 주행 프로세스 연결 종료 (카메라·웹은 계속 동작)")
            if self.on_drive_mode:
                self.on_drive_mode("F")
                # 주행이 꺼지면 후진 우회 표시를 풀어 화면이 실제 감시 상태를 보여 주게 함

    def publish(self, intrusion, timestamp):
        """
        함수이름: publish
        기능: 디바운싱된 전방 침입 여부와 마지막 추론 시각을 주행 프로세스로 보냅니다 (없으면 무시).
        인자:
            intrusion (bool): 디바운싱된 침입 여부
            timestamp (float | None): 마지막 추론 결과 시각 (time.time, 아직 없으면 None)
        리턴값:
            None: 반환값 없음
        """
        with self._lock:
            conn = self._conn
        if conn is None:
            return
        try:
            with self._send_lock:
                conn.send({"type": "safety", "intrusion": bool(intrusion), "ts": timestamp})
        except (OSError, ValueError):
            pass

    def stop(self):
        """
        함수이름: stop
        기능: 리스너와 연결을 닫고 소켓 파일을 지웁니다.
        인자: 없음
        리턴값:
            None: 반환값 없음
        """
        self._running = False
        with self._lock:
            conn, self._conn = self._conn, None
        if conn is not None:
            _hard_close(conn)
        if self._listener is not None:
            self._listener.close()
            self._listener = None
        if os.path.exists(self.address):
            try:
                os.unlink(self.address)
            except OSError:
                pass


class RemoteSafety:
    """
    클래스이름: RemoteSafety
    기능: 주행 프로세스용 전방 감시 대리 객체. Car.safety에 연결되며 SafetyController와 같은
          should_stop_motor / set_drive_mode 인터페이스를 제공합니다.
          should_stop_motor = (전방 침입 또는 감시 결과 끊김) 이고 후진("B")이 아닐 때 True.
          intrusion_alarm = 감시 결과가 살아 있고 전방 침입이 확인된 상태 (부저용, 구동 방향 무관).
    주요속성:
        stale_timeout (float): 감시 결과 끊김 판정 시간(초)
        _intrusion (bool): 마지막으로 받은 침입 여부
        _ts (float | None): 마지막으로 받은 추론 시각
        _mode (str): 현재 구동 방향 ("F" / "B")
        _conn (Connection | None): 현재 연결
    """

    def __init__(self, stale_timeout=SAFETY_STALE_TIMEOUT, address=DEFAULT_SAFETY_ADDRESS, authkey=SAFETY_AUTHKEY):
        """
        함수이름: __init__
        기능: 상태를 초기화합니다 (start에서 접속 스레드 시작). 접속 전에는 끊김 상태라 전진이 막힙니다.
        인자:
            stale_timeout (float): 감시 결과 끊김 판정 시간(초)
            address (str): 로컬 소켓 경로
            authkey (bytes): 접속 인증 키
        리턴값:
            None: 반환값 없음
        """
        self.stale_timeout = stale_timeout
        self.address = address
        self._authkey = authkey
        self._lock = threading.Lock()
        self._intrusion = False
        self._ts = None
        self._mode = "F"
        self._conn = None
        self._closed = False
        self._was_stale = None
        self._send_lock = threading.Lock()

    def start(self):
        """
        함수이름: start
        기능: 감시 프로세스 접속 스레드를 시작합니다.
        인자: 없음
        리턴값:
            None: 반환값 없음
        """
        threading.Thread(target=self._connect_loop, name="safety-link-client", daemon=True).start()

    def _connect_loop(self):
        """
        함수이름: _connect_loop
        기능: 감시 프로세스에 접속해 상태를 받습니다. 접속하면 현재 구동 방향을 다시 알려 주고,
              끊기면 1초 뒤 재접속합니다 (스레드 본체).
        인자: 없음
        리턴값:
            None: 반환값 없음
        """
        warned = False
        while not self._closed:
            try:
                conn = Client(self.address, family="AF_UNIX", authkey=self._authkey)
            except (OSError, EOFError):
                if not warned:
                    log.warning("[SAFETY-LINK] 전방 감시 프로세스(live_cam.py) 접속 대기 중 -> 그동안 전진 정지")
                    warned = True
                time.sleep(1.0)
                continue
            warned = False
            with self._lock:
                self._conn = conn
                mode = self._mode
            log.info("[SAFETY-LINK] 전방 감시 프로세스 접속 완료")
            with self._send_lock:
                self._send_mode(conn, mode)
            try:
                while not self._closed:
                    msg = conn.recv()
                    if isinstance(msg, dict) and msg.get("type") == "safety":
                        with self._lock:
                            self._intrusion = bool(msg.get("intrusion"))
                            self._ts = msg.get("ts")
            except (EOFError, OSError, TypeError):
                pass
            with self._lock:
                self._conn = None
            _hard_close(conn)
            if not self._closed:
                log.warning("[SAFETY-LINK] 전방 감시 프로세스 연결 끊김 -> 재접속 시도 (그동안 전진 정지)")
                time.sleep(1.0)

    @staticmethod
    def _send_mode(conn, mode):
        """
        함수이름: _send_mode
        기능: 구동 방향을 감시 프로세스에 보냅니다 (실패는 무시).
        인자:
            conn (Connection): 연결
            mode (str): "F" | "B"
        리턴값:
            None: 반환값 없음
        """
        try:
            conn.send({"type": "drive_mode", "mode": mode})
        except (OSError, ValueError):
            pass

    @property
    def stale(self):
        """
        함수이름: stale
        기능: 감시 결과가 stale_timeout 넘게 갱신되지 않았는지(또는 아직 없는지) 반환합니다.
        인자: 없음
        리턴값:
            bool: 끊김이면 True
        """
        with self._lock:
            ts = self._ts
        result = ts is None or (time.time() - float(ts)) > self.stale_timeout
        if result != self._was_stale:
            self._was_stale = result
            if result:
                log.warning("[SAFETY-LINK] 전방 감시 결과 끊김(%.1f초 초과) -> 전진 정지", self.stale_timeout)
            else:
                log.info("[SAFETY-LINK] 전방 감시 결과 수신 정상")
        return result

    @property
    def stop_reason(self):
        """
        함수이름: stop_reason
        기능: 지금 전진을 막는 이유를 문자열로 반환합니다 (로그용).
        인자: 없음
        리턴값:
            str: "감시 끊김" | "전방 장애물" | "없음"
        """
        if self.stale:
            return "감시 끊김"
        with self._lock:
            return "전방 장애물" if self._intrusion else "없음"

    @property
    def intrusion_alarm(self):
        """
        함수이름: intrusion_alarm
        기능: 부저용. 감시 결과가 살아 있고(끊김 아님) 전방 침입이 확인된 상태인지 반환합니다.
              구동 방향(후진 "B")과 상관없고, 감시 끊김만으로는 True가 되지 않습니다.
        인자: 없음
        리턴값:
            bool: 침입 확인 중이면 True
        """
        stale = self.stale
        with self._lock:
            return (not stale) and self._intrusion

    @property
    def should_stop_motor(self):
        """
        함수이름: should_stop_motor
        기능: 전진을 막아야 하는지 반환합니다. (침입 또는 끊김) 이고 후진이 아닐 때 True.
        인자: 없음
        리턴값:
            bool: 막아야 하면 True
        """
        stale = self.stale
        with self._lock:
            return (stale or self._intrusion) and self._mode != "B"

    def set_drive_mode(self, mode):
        """
        함수이름: set_drive_mode
        기능: 구동 방향을 기록하고 감시 프로세스에 알립니다. "B"이면 즉시 전방 정지를 우회합니다.
        인자:
            mode (str): "F" | "B"
        리턴값:
            None: 반환값 없음
        """
        mode = "B" if str(mode).upper() == "B" else "F"
        with self._lock:
            self._mode = mode
            conn = self._conn
        if conn is not None:
            with self._send_lock:
                self._send_mode(conn, mode)

    def close(self):
        """
        함수이름: close
        기능: 접속을 끊고 재접속을 멈춥니다.
        인자: 없음
        리턴값:
            None: 반환값 없음
        """
        self._closed = True
        with self._lock:
            conn, self._conn = self._conn, None
        if conn is not None:
            _hard_close(conn)
