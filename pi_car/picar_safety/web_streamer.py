"""
모듈이름: web_streamer.py
역할: 기존 live_cam.py의 8000번 포트 MJPEG 웹 서버 구조(/, /index.html, /stream.mjpg)를
      백그라운드 데몬 스레드로 구동하여, 단독 테스트 및 무선 본 시연 중에도 웹 브라우저로 접속해
      사다리꼴 감시 영역과 STOP/MOVING 판정 UI가 합성된 파이카 전방 화면을 실시간 시청할 수 있게 합니다.
주요구성:
    - LIVE_HTML_PAGE (상수): 브라우저 전체 화면 중앙 정렬 MJPEG 뷰어 HTML 문서
    - StreamingFrameBuffer (클래스): Condition 기반 스레드 안전 최신 JPEG 프레임·상태 공유 버퍼
    - StreamingHTTPServer (클래스): ThreadingMixIn 기반 다중 브라우저 동시 접속 HTTP 서버
    - StreamingRequestHandler (클래스): /, /index.html, /stream.mjpg, /status 요청 처리 핸들러
    - PiCarWebStreamer (클래스): 백그라운드 웹 서버 생명주기(start/push_frame/stop) 및 클라이언트 감지 관리기
연동모듈:
    - config.py (PiCarSafetyConfig 참조)
    - display_ui.py, main.py (매 프레임 합성된 오버레이 화면 전달)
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

from .config import PiCarSafetyConfig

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
  <title>Pi Camera Live - Safety Monitor</title>
</head>
<body style="margin:0; background:#000; display:flex; justify-content:center; align-items:center; height:100vh;">
  <img src="stream.mjpg" style="max-width:100%; max-height:100%;" />
</body>
</html>
"""


class StreamingFrameBuffer:
    """
    클래스이름: StreamingFrameBuffer
    기능: 추론·디스플레이 스레드가 생성한 최신 JPEG 바이트와 안전 상태 요약을 보관하고,
          Condition 알림으로 다수의 웹 브라우저 스트리밍 스레드에 즉시 브로드캐스트하는 버퍼 클래스입니다.
    주요속성:
        condition (threading.Condition): 새 프레임 도착 대기 및 깨우기용 동기화 객체
        frame_jpeg (Optional[bytes]): 가장 최근 인코딩된 JPEG 이미지 바이트열
        frame_seq (int): 프레임 갱신 순번 카운터
        active_clients (int): 현재 /stream.mjpg를 구독 중인 브라우저 클라이언트 수
        status_dict (Dict[str, object]): /status 엔드포인트 조회용 최신 상태 요약 사전
    주요메서드:
        update_jpeg: 새 JPEG 프레임 저장 및 대기 중인 모든 브라우저 스레드 깨우기
        update_status: 최신 안전 상태 요약 사전 갱신
        add_client / remove_client: 활성 스트리밍 접속자 수 증감
    """

    def __init__(self) -> None:
        """
        함수이름: __init__
        기능: 스레드 동기화 Condition, 프레임 시퀀스 번호 및 접속자 카운터를 초기화합니다.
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
            "car_state": "MOVING",
            "should_stop_motor": False,
            "drive_mode": "F",
            "intruding_count": 0,
        }

    def update_jpeg(self, jpeg_bytes: bytes) -> None:
        """
        함수이름: update_jpeg
        기능: 인코딩된 JPEG 바이트열을 버퍼에 기록하고 대기 중인 스트리밍 핸들러들에게 즉시 알립니다.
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
        기능: /status JSON 조회용 최신 파이카 안전 감시 상태를 스레드 안전하게 갱신합니다.
        인자:
            status_payload (Dict[str, object]): 상태 요약 딕셔너리
        리턴값:
            None: 반환값 없음
        """
        with self.condition:
            self.status_dict = dict(status_payload)

    def add_client(self) -> None:
        """
        함수이름: add_client
        기능: 새 브라우저 클라이언트가 /stream.mjpg 스트림을 열었을 때 접속자 수를 1 증가시킵니다.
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
        기능: 브라우저 클라이언트 연결이 끊겼을 때 접속자 수를 1 감소시킵니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        with self.condition:
            self.active_clients = max(0, self.active_clients - 1)


class StreamingHTTPServer(socketserver.ThreadingMixIn, server.HTTPServer):
    """
    클래스이름: StreamingHTTPServer
    기능: 여러 대의 노트북·스마트폰 브라우저가 동시에 접속해 영상을 볼 수 있도록 요청마다 데몬 스레드를
          할당하는 다중 스레드 HTTP 서버 클래스입니다.
    주요속성:
        allow_reuse_address (bool): 서버 재시작 시 포트 즉시 재사용 허용 플래그
        daemon_threads (bool): 메인 루프 종료 시 클라이언트 스레드 자동 정리 플래그
        frame_buffer (StreamingFrameBuffer): 공유 JPEG 프레임 및 상태 버퍼 인스턴스
        is_shutting_down (bool): 스트림 루프 안전 종료 신호 플래그
    """

    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: tuple[str, int],
        handler_cls: type[server.BaseHTTPRequestHandler],
        frame_buffer: StreamingFrameBuffer,
    ) -> None:
        """
        함수이름: __init__
        기능: 지정된 호스트·포트에 HTTP 서버를 바인딩하고 공유 프레임 버퍼를 연결합니다.
        인자:
            server_address (tuple[str, int]): 바인딩할 (호스트, 포트) 튜플
            handler_cls (type[server.BaseHTTPRequestHandler]): HTTP 요청 핸들러 클래스
            frame_buffer (StreamingFrameBuffer): 공유 프레임 버퍼 객체
        리턴값:
            None: 반환값 없음
        """
        self.frame_buffer = frame_buffer
        self.is_shutting_down: bool = False
        super().__init__(server_address, handler_cls)


class StreamingRequestHandler(server.BaseHTTPRequestHandler):
    """
    클래스이름: StreamingRequestHandler
    기능: 기존 live_cam.py와 동일한 URL(/, /index.html, /stream.mjpg) 및 상태 확인용(/status)
          GET 요청을 처리하는 HTTP 핸들러 클래스입니다.
    주요속성:
        server (StreamingHTTPServer): 상위 다중 스레드 스트리밍 서버 참조
    주요메서드:
        do_GET: 경로별 리다이렉트, HTML 페이지, MJPEG 멀티파트 스트림, JSON 상태 응답 전송
        log_message: 프레임마다 콘솔이 지저분해지지 않도록 기본 액세스 로그 억제
    """

    def do_GET(self) -> None:  # noqa: N802
        """
        함수이름: do_GET
        기능: 브라우저의 HTTP GET 요청 경로(/, /index.html, /stream.mjpg, /status)에 맞춰 응답을 전송합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        srv: StreamingHTTPServer = self.server  # type: ignore[assignment]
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
                payload = json.dumps(buf.status_dict).encode("utf-8")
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
                logger.debug("[PICAR-WEB] 브라우저 연결 종료 %s: %s", self.client_address, exc)
            finally:
                buf.remove_client()
            return

        self.send_error(404)
        self.end_headers()

    def log_message(self, fmt: str, *args: object) -> None:
        """
        함수이름: log_message
        기능: 표준 에러로 매 요청마다 출력되는 기본 HTTP 로그를 디버그 레벨로 낮춰 콘솔 가독성을 유지합니다.
        인자:
            fmt (str): 로그 포맷 문자열
            *args (object): 포맷 인자들
        리턴값:
            None: 반환값 없음
        """
        logger.debug("[PICAR-WEB] " + fmt, *args)


def _detect_local_ip() -> str:
    """
    함수이름: _detect_local_ip
    기능: 콘솔 접속 안내를 위해 현재 보드의 무선랜(Wi-Fi) 로컬 IP 주소를 추정하여 반환합니다.
    인자:
        없음
    리턴값:
        str: 감지된 로컬 IP 문자열 (감지 실패 시 "127.0.0.1")
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("10.255.255.255", 1))
        return str(sock.getsockname()[0])
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


class PiCarWebStreamer:
    """
    클래스이름: PiCarWebStreamer
    기능: 백그라운드 데몬 스레드에서 8000번 포트 MJPEG 웹 서버를 실행하고, 디스플레이 모듈이 그린
          오버레이 BGR 프레임을 JPEG로 인코딩하여 브라우저로 실시간 송출하는 관리 클래스입니다.
    주요속성:
        config (PiCarSafetyConfig): 웹 스트리밍 활성화 여부, 호스트, 포트(8000), JPEG 화질 설정 객체
        buffer (StreamingFrameBuffer): 최신 JPEG 프레임 및 접속자 수를 보유하는 공유 버퍼
        bound_port (int): 실제 바인딩된 TCP 포트 번호 (포트 0 지정 시 OS 할당 포트 확인 가능)
    주요메서드:
        start: 백그라운드 HTTP 스트리밍 스레드 시작
        should_render_frame: 현재 웹 접속자가 있거나 초기 프레임 준비가 필요한지 여부 반환
        push_bgr_frame / push_jpeg_bytes: 오버레이 프레임 JPEG 인코딩 및 브로드캐스트
        stop: 스트리밍 서버 및 데몬 스레드 안전 종료
    """

    def __init__(self, config: PiCarSafetyConfig) -> None:
        """
        함수이름: __init__
        기능: 웹 스트리머 인스턴스와 내부 공유 프레임 버퍼를 초기화합니다.
        인자:
            config (PiCarSafetyConfig): 웹 서버 포트 및 화질 설정이 담긴 객체
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self.buffer = StreamingFrameBuffer()
        self._server: Optional[StreamingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self.bound_port: int = config.web_stream_port
        self._last_encode_ts: float = 0.0

    @property
    def is_running(self) -> bool:
        """
        함수이름: is_running
        기능: 현재 백그라운드 MJPEG 웹 서버가 구동 중인지 여부를 반환합니다.
        인자:
            없음
        리턴값:
            bool: 서버가 실행 중이면 True, 아니면 False
        """
        return self._server is not None and self._thread is not None and self._thread.is_alive()

    @property
    def has_clients(self) -> bool:
        """
        함수이름: has_clients
        기능: 현재 1대 이상의 웹 브라우저가 /stream.mjpg 스트림에 접속해 시청 중인지 반환합니다.
        인자:
            없음
        리턴값:
            bool: 접속 중인 클라이언트가 있으면 True, 없으면 False
        """
        with self.buffer.condition:
            return self.buffer.active_clients > 0

    def should_render_frame(self) -> bool:
        """
        함수이름: should_render_frame
        기능: 웹 스트리밍을 위해 이번 프레임의 오버레이 합성 및 JPEG 인코딩이 필요한지 판별합니다.
              (보드 내부 추론·정지 신호 성능을 최우선으로 보장하기 위해 접속 중일 때도 WEB_MAX_FPS 주기로만 인코딩합니다.)
        인자:
            없음
        리턴값:
            bool: 웹 송출용 프레임 갱신이 필요하면 True, 건너뛰어 CPU를 아껴야 하면 False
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
        기능: WEB_STREAM_ENABLED 설정이 켜져 있을 때 백그라운드 데몬 스레드로 HTTP MJPEG 서버를 시작합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        if not self.config.web_stream_enabled or self._server is not None:
            return

        bind_host = "" if self.config.web_stream_host == "0.0.0.0" else self.config.web_stream_host
        self._server = StreamingHTTPServer(
            (bind_host, int(self.config.web_stream_port)),
            StreamingRequestHandler,
            self.buffer,
        )
        self.bound_port = int(self._server.server_address[1])
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            name="PiCarWebStreamThread",
            daemon=True,
        )
        self._thread.start()

        local_ip = _detect_local_ip()
        logger.info(
            "[PICAR-WEB] 라이브 웹 스트리밍 시작됨 -> http://%s:%d (스트림: /stream.mjpg)",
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
        기능: 이미 인코딩된 JPEG 바이트열과 선택적 상태 요약 사전을 스트리밍 버퍼에 즉시 게시합니다.
        인자:
            jpeg_bytes (bytes): 전송할 JPEG 이미지 바이트열
            status_payload (Optional[Dict[str, object]]): /status 조회용 최신 안전 상태 요약 사전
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
        기능: OpenCV BGR 오버레이 프레임을 설정된 화질의 JPEG로 인코딩하여 웹 스트리밍 버퍼에 갱신합니다.
        인자:
            bgr_frame (Optional[object]): UI 오버레이가 그려진 OpenCV BGR 이미지 배열
            status_payload (Optional[Dict[str, object]]): /status 조회용 안전 상태 요약 사전
        리턴값:
            bool: 정상적으로 JPEG 인코딩 및 버퍼 갱신이 수행되었으면 True, 건너뛰었으면 False
        """
        if status_payload is not None:
            self.buffer.update_status(status_payload)

        if not self.should_render_frame() or bgr_frame is None or not _HAS_CV2:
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
        기능: 대기 중인 모든 스트림 스레드를 깨우고 백그라운드 HTTP 서버를 안전하게 종료합니다.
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
        logger.info("[PICAR-WEB] 라이브 웹 스트리밍 종료 완료")
