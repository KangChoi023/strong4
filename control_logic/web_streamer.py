"""
모듈이름: web_streamer.py
역할: 관제 디바이스 보드에서도 live_cam.py와 동일한 8000번 포트 웹 서버(/, /index.html, /stream.mjpg)를
      백그라운드 데몬 스레드로 구동하여, 천장 파이카메라가 보는 탑뷰와 침입(적색)·최적경로(녹색) 하이라이팅 화면을
      웹 브라우저로 실시간 모니터링할 수 있게 합니다.
주요구성:
    - LIVE_HTML_PAGE (상수): 브라우저 전체화면 중앙 정렬 MJPEG 뷰어 HTML 문자열
    - ControlStreamBuffer (클래스): Condition 기반 스레드 안전 최신 JPEG 프레임 및 관제 상태 버퍼
    - ControlStreamingHTTPServer (클래스): ThreadingMixIn 다중 접속 HTTP 서버
    - ControlStreamingHandler (클래스): /, /index.html, /stream.mjpg, /status 요청 처리 핸들러
    - ControlWebStreamer (클래스): 백그라운드 웹 서버 구동 및 WEB_MAX_FPS 속도 제한 송출 관리기
연동모듈:
    - config.py (ControlConfig 참조)
    - visualizer.py (ControlVisualizer에서 오버레이 합성 프레임 전달)
"""

from __future__ import annotations

from http import server
import json
import logging
import socket
import socketserver
import threading
import time
from typing import Dict, Optional

from .config import ControlConfig

logger = logging.getLogger(__name__)

try:
    import cv2  # type: ignore

    _HAS_CV2 = True
except ImportError:
    cv2 = None
    _HAS_CV2 = False

# ============================================================================
# [상수구역] live_cam.py와 동일한 경로(stream.mjpg) 기반 전체화면 다크 뷰어 HTML
# ============================================================================
LIVE_HTML_PAGE: str = """\
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>AGV Control Top-View Live</title>
</head>
<body style="margin:0; background:#000; display:flex; justify-content:center; align-items:center; height:100vh;">
  <img src="stream.mjpg" style="max-width:100%; max-height:100%;" />
</body>
</html>
"""


class ControlStreamBuffer:
    """
    클래스이름: ControlStreamBuffer
    기능: 관제 오버레이 시각화기가 생성한 최신 JPEG 프레임과 관제 FSM 상태 요약을 스레드 안전하게 보관하고,
          Condition 알림으로 접속 중인 모든 웹 브라우저 스레드에 전달하는 버퍼 클래스입니다.
    주요속성:
        condition (threading.Condition): 프레임 갱신 대기 및 알림용 동기화 객체
        frame_jpeg (Optional[bytes]): 가장 최근 인코딩된 JPEG 바이트열
        frame_seq (int): 프레임 갱신 순번 카운터
        active_clients (int): 현재 /stream.mjpg에 접속 중인 브라우저 수
        status_dict (Dict[str, object]): /status 조회용 관제 상태 요약 사전
    주요메서드:
        update_jpeg: 새 JPEG 프레임 저장 및 대기 스레드 깨우기
        update_status: 최신 관제 FSM·위치·링버퍼 상태 사전 갱신
        add_client / remove_client: 활성 브라우저 접속자 수 증감
    """

    def __init__(self) -> None:
        """
        함수이름: __init__
        기능: 동기화 Condition, 프레임 시퀀스 카운터 및 초기 상태 사전을 생성합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.condition = threading.Condition()
        self.frame_jpeg: Optional[bytes] = None
        self.frame_seq: int = 0
        self.active_clients: int = 0
        self.status_dict: Dict[str, object] = {
            "fsm_state": "IDLE",
            "curr_node": "N1",
            "active_sector": None,
            "heading": "E",
            "ring_buffer": [],
        }

    def update_jpeg(self, jpeg_bytes: bytes) -> None:
        """
        함수이름: update_jpeg
        기능: 새 JPEG 프레임을 저장하고 대기 중인 스트리밍 핸들러 스레드들을 깨웁니다.
        인자:
            jpeg_bytes (bytes): 전송할 단일 프레임 JPEG 바이트열
        리턴값:
            None: 반환값 없음
        """
        with self.condition:
            self.frame_jpeg = jpeg_bytes
            self.frame_seq += 1
            self.condition.notify_all()

    def update_status(self, status_payload: Dict[str, object]) -> None:
        """
        함수이름: update_status
        기능: /status 엔드포인트용 최신 관제 상태 사전을 갱신합니다.
        인자:
            status_payload (Dict[str, object]): 관제 상태 요약 딕셔너리
        리턴값:
            None: 반환값 없음
        """
        with self.condition:
            self.status_dict = dict(status_payload)

    def add_client(self) -> None:
        """
        함수이름: add_client
        기능: 브라우저가 /stream.mjpg에 접속했을 때 클라이언트 수를 1 증가시킵니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        with self.condition:
            self.active_clients += 1

    def remove_client(self) -> None:
        """
        함수이름: remove_client
        기능: 브라우저 연결 종료 시 클라이언트 수를 1 감소시킵니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        with self.condition:
            self.active_clients = max(0, self.active_clients - 1)


class ControlStreamingHTTPServer(socketserver.ThreadingMixIn, server.HTTPServer):
    """
    클래스이름: ControlStreamingHTTPServer
    기능: 다수의 브라우저 동시 접속을 데몬 스레드로 처리하는 관제 MJPEG HTTP 서버 클래스입니다.
    주요속성:
        allow_reuse_address (bool): 서버 재시작 시 포트 즉시 재사용 허용 여부
        daemon_threads (bool): 메인 프로세스 종료 시 요청 스레드 자동 정리 여부
        frame_buffer (ControlStreamBuffer): 공유 프레임 및 상태 버퍼
        is_shutting_down (bool): 서버 종료 진행 여부 플래그
    """

    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: tuple[str, int],
        handler_cls: type[server.BaseHTTPRequestHandler],
        frame_buffer: ControlStreamBuffer,
    ) -> None:
        """
        함수이름: __init__
        기능: 지정된 주소·포트에 HTTP 서버를 바인딩하고 공유 버퍼를 연결합니다.
        인자:
            server_address (tuple[str, int]): 바인딩할 (호스트, 포트) 튜플
            handler_cls (type[server.BaseHTTPRequestHandler]): HTTP 요청 핸들러 클래스
            frame_buffer (ControlStreamBuffer): 공유 스트림 버퍼 인스턴스
        리턴값:
            None: 반환값 없음
        """
        self.frame_buffer = frame_buffer
        self.is_shutting_down: bool = False
        super().__init__(server_address, handler_cls)


class ControlStreamingHandler(server.BaseHTTPRequestHandler):
    """
    클래스이름: ControlStreamingHandler
    기능: live_cam.py와 동일한 /, /index.html, /stream.mjpg 경로와 관제 상태 확인용 /status 요청을 처리합니다.
    주요속성:
        server (ControlStreamingHTTPServer): 상위 다중 스레드 HTTP 서버 참조
    주요메서드:
        do_GET: 경로별 리다이렉트, HTML 뷰어, MJPEG 멀티파트 스트림, JSON 상태 반환
        log_message: 프레임 요청 로그로 콘솔이 가려지지 않도록 디버그 레벨로 억제
    """

    def do_GET(self) -> None:  # noqa: N802
        """
        함수이름: do_GET
        기능: HTTP GET 경로(/, /index.html, /stream.mjpg, /status)에 대응하는 응답을 전송합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        srv: ControlStreamingHTTPServer = self.server  # type: ignore[assignment]
        buf = srv.frame_buffer
        clean_path = self.path.split("?", 1)[0]

        if clean_path == "/":
            self.send_response(301)
            self.send_header("Location", "/index.html")
            self.end_headers()
            return

        if clean_path == "/index.html":
            content = LIVE_HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)
            return

        if clean_path == "/status":
            with buf.condition:
                payload = json.dumps(buf.status_dict, ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
            return

        if clean_path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Age", "0")
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header(
                "Content-Type", "multipart/x-mixed-replace; boundary=FRAME"
            )
            self.end_headers()

            buf.add_client()
            last_sent_seq = -1
            try:
                while not srv.is_shutting_down:
                    with buf.condition:
                        if buf.frame_jpeg is None or buf.frame_seq == last_sent_seq:
                            buf.condition.wait(timeout=0.5)
                        if srv.is_shutting_down:
                            break
                        if buf.frame_jpeg is None or buf.frame_seq == last_sent_seq:
                            continue
                        jpeg = buf.frame_jpeg
                        last_sent_seq = buf.frame_seq

                    self.wfile.write(b"--FRAME\r\n")
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpeg)))
                    self.end_headers()
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError, OSError) as exc:
                logger.debug("[CONTROL-WEB] 브라우저 연결 종료 %s: %s", self.client_address, exc)
            finally:
                buf.remove_client()
            return

        self.send_error(404)
        self.end_headers()

    def log_message(self, fmt: str, *args: object) -> None:
        """
        함수이름: log_message
        기능: HTTP 기본 요청 로그를 디버그 레벨로 낮춰 QA 관제 로그 가독성을 유지합니다.
        인자:
            fmt (str): 로그 포맷 문자열
            *args (object): 포맷 인자 목록
        리턴값:
            None: 반환값 없음
        """
        logger.debug("[CONTROL-WEB] " + fmt, *args)


def _detect_local_ip() -> str:
    """
    함수이름: _detect_local_ip
    기능: 접속 안내 로그 출력을 위해 관제 보드의 현재 네트워크 로컬 IP 주소를 감지합니다.
    인자:
        없음
    리턴값:
        str: 감지된 로컬 IP 주소 문자열 (실패 시 "127.0.0.1")
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("10.255.255.255", 1))
        return str(sock.getsockname()[0])
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


class ControlWebStreamer:
    """
    클래스이름: ControlWebStreamer
    기능: 관제 디바이스에서 백그라운드 데몬 스레드로 8000번 포트 MJPEG 웹 서버를 구동하고,
          관제 추론·경로탐색 성능을 해치지 않도록 WEB_MAX_FPS(기본 5 FPS) 주기로만 JPEG 인코딩을 수행하는 클래스입니다.
    주요속성:
        config (ControlConfig): 웹 서버 활성화, 호스트, 포트(8000), 화질 및 최대 FPS 설정 객체
        buffer (ControlStreamBuffer): 공유 프레임 및 상태 버퍼
        bound_port (int): 실제 바인딩된 TCP 포트 번호
    주요메서드:
        start / stop: 백그라운드 웹 스트리밍 서버 기동 및 종료
        should_encode_frame: 이번 프레임에 웹 송출용 JPEG 인코딩이 필요한지 판별
        push_bgr_frame / push_jpeg_bytes: 오버레이 프레임 인코딩 및 송출 버퍼 게시
    """

    def __init__(self, config: ControlConfig) -> None:
        """
        함수이름: __init__
        기능: 관제 웹 스트리머와 공유 프레임 버퍼, 인코딩 주기 타이머를 초기화합니다.
        인자:
            config (ControlConfig): 관제 설정 객체
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self.buffer = ControlStreamBuffer()
        self._server: Optional[ControlStreamingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self.bound_port: int = config.web_stream_port
        self._last_encode_ts: float = 0.0

    @property
    def is_running(self) -> bool:
        """
        함수이름: is_running
        기능: 백그라운드 HTTP 스트리밍 스레드가 현재 실행 중인지 반환합니다.
        인자:
            없음
        리턴값:
            bool: 실행 중이면 True, 아니면 False
        """
        return self._server is not None and self._thread is not None and self._thread.is_alive()

    def should_encode_frame(self) -> bool:
        """
        함수이름: should_encode_frame
        기능: 브라우저 미접속 시에는 인코딩을 생략(첫 시드 1장 제외)하고, 접속 중일 때도 WEB_MAX_FPS 간격이
              도래했을 때만 True를 반환하여 관제 CPU 자원을 보호합니다.
        인자:
            없음
        리턴값:
            bool: 이번 프레임에 JPEG 인코딩을 수행해야 하면 True, 건너뛰면 False
        """
        if not self.is_running:
            return False
        with self.buffer.condition:
            if self.buffer.frame_jpeg is None:
                return True
            if self.buffer.active_clients <= 0:
                return False
        min_interval = 1.0 / max(0.5, float(self.config.web_max_fps))
        return (time.perf_counter() - self._last_encode_ts) >= min_interval

    def start(self) -> None:
        """
        함수이름: start
        기능: WEB_STREAM_ENABLED가 True일 때 백그라운드 데몬 스레드로 8000번 포트 웹 서버를 기동합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        if not self.config.web_stream_enabled or self._server is not None:
            return

        bind_host = "" if self.config.web_stream_host == "0.0.0.0" else self.config.web_stream_host
        self._server = ControlStreamingHTTPServer(
            (bind_host, int(self.config.web_stream_port)),
            ControlStreamingHandler,
            self.buffer,
        )
        self.bound_port = int(self._server.server_address[1])
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            name="ControlWebStreamThread",
            daemon=True,
        )
        self._thread.start()

        local_ip = _detect_local_ip()
        logger.info(
            "[CONTROL-WEB] 관제 탑뷰 라이브 스트리밍 시작됨 -> http://%s:%d (스트림: /stream.mjpg)",
            local_ip,
            self.bound_port,
        )

    def push_jpeg_bytes(
        self,
        jpeg_bytes: bytes,
        status_payload: Optional[Dict[str, object]] = None,
    ) -> None:
        """
        함수이름: push_jpeg_bytes
        기능: 인코딩된 JPEG 바이트열과 상태 사전을 공유 버퍼에 즉시 기록합니다.
        인자:
            jpeg_bytes (bytes): JPEG 이미지 바이트열
            status_payload (Optional[Dict[str, object]]): /status 응답용 관제 상태 사전
        리턴값:
            None: 반환값 없음
        """
        if status_payload is not None:
            self.buffer.update_status(status_payload)
        self.buffer.update_jpeg(jpeg_bytes)

    def push_bgr_frame(
        self,
        bgr_frame: Optional[object],
        status_payload: Optional[Dict[str, object]] = None,
    ) -> bool:
        """
        함수이름: push_bgr_frame
        기능: 관제 오버레이가 그려진 BGR 프레임을 설정 화질의 JPEG로 압축해 웹 스트리밍 버퍼에 갱신합니다.
        인자:
            bgr_frame (Optional[object]): 오버레이 합성 완료된 BGR 프레임
            status_payload (Optional[Dict[str, object]]): /status 응답용 관제 상태 사전
        리턴값:
            bool: 인코딩 및 송출 버퍼 갱신이 수행되었으면 True, 생략되었으면 False
        """
        if status_payload is not None:
            self.buffer.update_status(status_payload)

        if not self.should_encode_frame() or bgr_frame is None or not _HAS_CV2:
            return False

        encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(self.config.web_jpeg_quality)]
        ok, encoded = cv2.imencode(".jpg", bgr_frame, encode_params)
        if not ok:
            return False

        self._last_encode_ts = time.perf_counter()
        self.buffer.update_jpeg(encoded.tobytes())
        return True

    def stop(self) -> None:
        """
        함수이름: stop
        기능: 대기 중인 스트림 스레드를 깨우고 백그라운드 HTTP 서버를 안전하게 종료합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        if self._server is None:
            return

        self._server.is_shutting_down = True
        with self.buffer.condition:
            self.buffer.condition.notify_all()

        self._server.shutdown()
        self._server.server_close()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

        self._server = None
        self._thread = None
        logger.info("[CONTROL-WEB] 관제 탑뷰 라이브 스트리밍 종료 완료")
