"""
모듈이름: vision_link.py
역할: 관제 보드에서 상시 실행되는 비전 감시 프로세스(live_cam.py: 카메라 + ONNX + 웹 + 녹화)와
      관제 메인 프로세스(main.py: 맵·FSM·MQTT)를 보드 내부 로컬 소켓(AF_UNIX)으로 연결합니다.
      - 감시 -> 메인: 매 추론 프레임의 탐지 결과 {obstacle_bboxes, agv_bboxes, timestamp} (영상 프레임은 보내지 않음)
      - 메인 -> 감시: 매 FSM 스텝의 화면 표시용 상태 {fsm_state, pose, ring_buffer, planned_remaining_nodes}
      카메라는 감시 프로세스만 열기 때문에, 메인을 멈추거나 다시 시작해도 웹 화면은 끊기지 않습니다.
주요구성:
    - DEFAULT_LINK_ADDRESS / LINK_AUTHKEY (상수): 로컬 소켓 경로 및 인증 키
    - VisionLinkServer (클래스): 감시 프로세스 측 서버 (탐지 결과 송신, 메인 오버레이 상태 수신)
    - RemoteVisionSource (클래스): 메인 프로세스 측 VisionSource 구현 (탐지 결과 수신, 오버레이 상태 송신, 자동 재접속)
    - build_overlay_state / parse_overlay_state (함수): 화면 표시용 상태 직렬화·복원
연동모듈:
    - live_cam.py (VisionLinkServer 사용), main.py (RemoteVisionSource 기본 사용)
    - vision_interface.py (VisionInferencePacket, VisionSource)
"""

from __future__ import annotations

from collections import deque
from dataclasses import asdict
import logging
from multiprocessing.connection import Client, Connection, Listener
import os
import socket
import threading
import time
from typing import Deque, Dict, List, Optional, Sequence, Tuple

from .map_graph import AGVPose
from .ring_buffer import RingBufferSnapshot
from .state_machine import FSMState
from .vision_interface import VisionInferencePacket, VisionSource

logger = logging.getLogger(__name__)

DEFAULT_LINK_ADDRESS: str = "/tmp/agv_control_vision.sock"
LINK_AUTHKEY: bytes = b"agv-control-vision"


def _hard_close(conn: Connection) -> None:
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


def build_overlay_state(
    fsm_state: FSMState,
    pose: AGVPose,
    ring_snapshot: RingBufferSnapshot,
    planned_remaining_nodes: Sequence[str],
) -> Dict[str, object]:
    """
    함수이름: build_overlay_state
    기능: 메인의 FSM 스텝 결과를 감시 프로세스로 보낼 화면 표시용 상태 사전으로 만듭니다.
    인자:
        fsm_state (FSMState): 현재 FSM 상태
        pose (AGVPose): 현재 파이카 위치 스냅샷
        ring_snapshot (RingBufferSnapshot): 현재 링버퍼 스냅샷
        planned_remaining_nodes (Sequence[str]): 남은 계획 노드
    리턴값:
        Dict[str, object]: 직렬화 가능한 상태 사전
    """
    return {
        "fsm_state": fsm_state.value,
        "pose": asdict(pose),
        "ring": asdict(ring_snapshot),
        "planned_remaining_nodes": list(planned_remaining_nodes),
    }


def parse_overlay_state(
    overlay: Dict[str, object],
) -> Tuple[FSMState, AGVPose, RingBufferSnapshot, List[str]]:
    """
    함수이름: parse_overlay_state
    기능: build_overlay_state()로 받은 사전을 시각화기 입력 객체로 복원합니다.
    인자:
        overlay (Dict[str, object]): 메인이 보낸 화면 표시용 상태
    리턴값:
        Tuple[FSMState, AGVPose, RingBufferSnapshot, List[str]]: FSM 상태, 위치, 링버퍼, 남은 계획 노드
    """
    pose_d = dict(overlay["pose"])  # type: ignore[arg-type]
    pose_d["node_history"] = tuple(pose_d.get("node_history", ()))
    ring_d = dict(overlay["ring"])  # type: ignore[arg-type]
    ring_d["buffer"] = tuple(ring_d.get("buffer", ()))
    return (
        FSMState(str(overlay["fsm_state"])),
        AGVPose(**pose_d),
        RingBufferSnapshot(**ring_d),
        [str(n) for n in overlay.get("planned_remaining_nodes", [])],  # type: ignore[union-attr]
    )


class VisionLinkServer:
    """
    클래스이름: VisionLinkServer
    기능: 비전 감시 프로세스에서 로컬 소켓을 열고 메인 프로세스 1개의 접속을 받아, 탐지 결과를 보내고
          메인이 보내는 화면 표시용 상태를 보관합니다. 한 번에 메인 1개만 받으며, 접속 중인 메인이 끊겨야 새 메인을 받습니다.
    주요속성:
        address (str): 로컬 소켓 경로
        _listener (Optional[Listener]): 접속 대기 리스너
        _conn (Optional[Connection]): 현재 접속한 메인 연결
        _overlay (Optional[Dict[str, object]]): 메인이 마지막으로 보낸 화면 표시용 상태
        _overlay_time (Optional[float]): 그 상태를 받은 시각 (time.monotonic)
        _lock (threading.Lock): 연결·상태 보호용 락
        _send_lock (threading.Lock): 송신 직렬화용 락 (수신 스레드와 분리해 교착 방지)
    """

    def __init__(self, address: str = DEFAULT_LINK_ADDRESS, authkey: bytes = LINK_AUTHKEY) -> None:
        """
        함수이름: __init__
        기능: 서버 설정을 보관합니다 (start에서 소켓을 엽니다).
        인자:
            address (str): 로컬 소켓 경로
            authkey (bytes): 접속 인증 키
        리턴값:
            None: 반환값 없음
        """
        self.address = address
        self._authkey = authkey
        self._listener: Optional[Listener] = None
        self._conn: Optional[Connection] = None
        self._overlay: Optional[Dict[str, object]] = None
        self._overlay_time: Optional[float] = None
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._running = False

    @property
    def main_connected(self) -> bool:
        """
        함수이름: main_connected
        기능: 메인 프로세스가 접속해 있는지 반환합니다.
        인자:
            없음
        리턴값:
            bool: 접속 중이면 True
        """
        with self._lock:
            return self._conn is not None

    def start(self) -> None:
        """
        함수이름: start
        기능: 이전 실행이 남긴 소켓 파일을 지우고 리스너를 연 뒤 접속 대기 스레드를 시작합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        if os.path.exists(self.address):
            os.unlink(self.address)
        self._listener = Listener(self.address, family="AF_UNIX", authkey=self._authkey)
        self._running = True
        threading.Thread(target=self._accept_loop, name="vision-link-accept", daemon=True).start()
        logger.info("[VISION-LINK] 메인 접속 대기: %s", self.address)

    def _accept_loop(self) -> None:
        """
        함수이름: _accept_loop
        기능: 메인 접속을 받아 수신 스레드를 시작합니다. 이미 접속한 메인이 있으면 새 접속은 거절합니다 (두 메인이 번갈아 접속하는 것 방지) (스레드 본체).
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        while self._running and self._listener is not None:
            try:
                conn = self._listener.accept()
            except Exception as exc:
                if self._running:
                    logger.warning("[VISION-LINK] 접속 수락 실패: %s", exc)
                    time.sleep(0.5)
                continue
            with self._lock:
                busy = self._conn is not None
                if not busy:
                    self._conn = conn
            if busy:
                logger.warning("[VISION-LINK] 이미 메인 프로세스가 접속 중 -> 새 접속 거절 (메인 프로세스가 두 개 실행 중인지 확인)")
                _hard_close(conn)
                continue
            logger.info("[VISION-LINK] 메인 프로세스 접속")
            threading.Thread(target=self._recv_loop, args=(conn,), name="vision-link-recv", daemon=True).start()

    def _recv_loop(self, conn: Connection) -> None:
        """
        함수이름: _recv_loop
        기능: 메인이 보내는 화면 표시용 상태를 받아 보관합니다. 연결이 끊기면 정리합니다 (스레드 본체).
        인자:
            conn (Connection): 메인 연결
        리턴값:
            None: 반환값 없음
        """
        try:
            while True:
                msg = conn.recv()
                if isinstance(msg, dict) and msg.get("type") == "overlay":
                    with self._lock:
                        self._overlay = msg
                        self._overlay_time = time.monotonic()
        except (EOFError, OSError, TypeError):
            pass
        self._drop(conn)

    def _drop(self, conn: Connection) -> None:
        """
        함수이름: _drop
        기능: 끊긴 연결이 현재 연결이면 비우고 닫습니다.
        인자:
            conn (Connection): 정리할 연결
        리턴값:
            None: 반환값 없음
        """
        with self._lock:
            was_current = self._conn is conn
            if was_current:
                self._conn = None
        _hard_close(conn)
        if was_current:
            logger.info("[VISION-LINK] 메인 프로세스 연결 종료 (카메라·웹은 계속 동작)")

    def publish(self, packet: VisionInferencePacket) -> None:
        """
        함수이름: publish
        기능: 탐지 결과를 메인에 보냅니다 (영상 프레임 제외). 메인이 없으면 아무것도 하지 않습니다.
        인자:
            packet (VisionInferencePacket): 이번 프레임 추론 결과
        리턴값:
            None: 반환값 없음
        """
        with self._lock:
            conn = self._conn
        if conn is None:
            return
        msg = {
            "type": "vision",
            "obstacle_bboxes": [tuple(float(v) for v in b) for b in packet.obstacle_bboxes],
            "agv_bboxes": [tuple(float(v) for v in b) for b in packet.agv_bboxes],
            "timestamp": packet.timestamp if packet.timestamp is not None else time.time(),
        }
        try:
            with self._send_lock:
                conn.send(msg)
        except (OSError, ValueError):
            self._drop(conn)

    def latest_overlay(self, max_age: float) -> Optional[Dict[str, object]]:
        """
        함수이름: latest_overlay
        기능: 메인이 max_age초 안에 보낸 화면 표시용 상태를 반환합니다 (오래됐거나 없으면 None).
        인자:
            max_age (float): 허용 경과 시간(초)
        리턴값:
            Optional[Dict[str, object]]: 오버레이 상태 사전 또는 None
        """
        with self._lock:
            if self._overlay is None or self._overlay_time is None:
                return None
            if time.monotonic() - self._overlay_time > max_age:
                return None
            return self._overlay

    def stop(self) -> None:
        """
        함수이름: stop
        기능: 리스너와 연결을 닫고 소켓 파일을 지웁니다.
        인자:
            없음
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


class RemoteVisionSource(VisionSource):
    """
    클래스이름: RemoteVisionSource
    기능: 관제 메인 프로세스용 VisionSource. 비전 감시 프로세스에 접속해 탐지 결과를 받아
          VisionInferencePacket(frame=None)으로 돌려주고, 화면 표시용 상태를 되돌려 보냅니다.
          감시 프로세스가 아직 없거나 재시작되면 자동으로 다시 접속하며, 그동안 read_inference는 기다립니다
          (탐지 결과 없이 장애물이 없다고 가정해 경로를 바꾸지 않기 위함).
    주요속성:
        address (str): 로컬 소켓 경로
        _queue (Deque[VisionInferencePacket]): 받은 탐지 결과 대기열 (오래된 것부터 버림)
        _conn (Optional[Connection]): 현재 연결
        _cond (threading.Condition): 대기열 알림용 조건 변수
        _closed (bool): close() 호출 여부
    """

    def __init__(
        self,
        address: str = DEFAULT_LINK_ADDRESS,
        authkey: bytes = LINK_AUTHKEY,
        max_queue: int = 30,
        wait_log_interval: float = 5.0,
    ) -> None:
        """
        함수이름: __init__
        기능: 접속 스레드를 시작합니다.
        인자:
            address (str): 로컬 소켓 경로
            authkey (bytes): 접속 인증 키
            max_queue (int): 탐지 결과 대기열 최대 길이
            wait_log_interval (float): 감시 프로세스 대기 경고 로그 간격(초)
        리턴값:
            None: 반환값 없음
        """
        self.address = address
        self._authkey = authkey
        self._queue: Deque[VisionInferencePacket] = deque(maxlen=max_queue)
        self._conn: Optional[Connection] = None
        self._cond = threading.Condition()
        self._send_lock = threading.Lock()
        self._closed = False
        self._wait_log_interval = wait_log_interval
        threading.Thread(target=self._connect_loop, name="vision-link-client", daemon=True).start()

    def _connect_loop(self) -> None:
        """
        함수이름: _connect_loop
        기능: 감시 프로세스에 접속하고 탐지 결과를 받아 대기열에 넣습니다. 끊기면 1초 뒤 다시 접속합니다 (스레드 본체).
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        warned = False
        while not self._closed:
            try:
                conn = Client(self.address, family="AF_UNIX", authkey=self._authkey)
            except (OSError, EOFError):
                if not warned:
                    logger.warning("[VISION-LINK] 비전 감시 프로세스(live_cam.py) 접속 대기 중: %s", self.address)
                    warned = True
                time.sleep(1.0)
                continue
            warned = False
            with self._send_lock:
                self._conn = conn
            logger.info("[VISION-LINK] 비전 감시 프로세스 접속 완료")
            try:
                while not self._closed:
                    msg = conn.recv()
                    if isinstance(msg, dict) and msg.get("type") == "vision":
                        pkt = VisionInferencePacket(
                            frame=None,
                            obstacle_bboxes=[tuple(b) for b in msg["obstacle_bboxes"]],
                            agv_bboxes=[tuple(b) for b in msg["agv_bboxes"]],
                            timestamp=float(msg["timestamp"]),
                        )
                        with self._cond:
                            self._queue.append(pkt)
                            self._cond.notify_all()
            except (EOFError, OSError, TypeError):
                pass
            with self._send_lock:
                self._conn = None
            _hard_close(conn)
            if not self._closed:
                logger.warning("[VISION-LINK] 비전 감시 프로세스 연결 끊김 -> 재접속 시도")
                time.sleep(1.0)

    def read_inference(self) -> Optional[VisionInferencePacket]:
        """
        함수이름: read_inference
        기능: 다음 탐지 결과를 반환합니다. 아직 없으면 올 때까지 기다리고, close() 후에는 None을 반환합니다.
        인자:
            없음
        리턴값:
            Optional[VisionInferencePacket]: 탐지 결과 패킷 (frame은 항상 None), 종료 시 None
        """
        waited_since = time.monotonic()
        with self._cond:
            while not self._queue:
                if self._closed:
                    return None
                self._cond.wait(timeout=0.5)
                if not self._queue and time.monotonic() - waited_since >= self._wait_log_interval:
                    logger.warning("[VISION-LINK] %.0f초째 탐지 결과 없음 (관제 판단 대기 중)", self._wait_log_interval)
                    waited_since = time.monotonic()
            return self._queue.popleft()

    def send_overlay(self, overlay: Dict[str, object]) -> None:
        """
        함수이름: send_overlay
        기능: 화면 표시용 상태를 감시 프로세스로 보냅니다 (연결이 없거나 실패하면 무시).
        인자:
            overlay (Dict[str, object]): fsm_state, pose, ring_buffer, planned_remaining_nodes 등
        리턴값:
            None: 반환값 없음
        """
        with self._send_lock:
            conn = self._conn
            if conn is None:
                return
            try:
                conn.send({"type": "overlay", **overlay})
            except (OSError, ValueError):
                pass

    def close(self) -> None:
        """
        함수이름: close
        기능: 접속을 끊고 대기 중인 read_inference를 깨웁니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self._closed = True
        with self._send_lock:
            conn, self._conn = self._conn, None
        if conn is not None:
            _hard_close(conn)
        with self._cond:
            self._cond.notify_all()
