"""
모듈이름: main.py
역할: 파이카(AGV) 보드에서 전방 카메라 캡처 -> 1인칭 ONNX 추론 -> 사다리꼴 침입(B방식)·정지 판정 ->
      8000포트 웹 스트리밍 및 디스플레이 출력의 4단계 파이프라인을 구동하는 최상위 진입점입니다.
주요구성:
    - LatestFrameInferenceWorker (클래스): 카메라·웹 송출 루프와 분리되어 항상 가장 최신 프레임만 지연 없이 추론하는 비동기 워커
    - run_safety_pipeline (함수): 동기/비동기 모드를 지원하는 파이카 전방 안전 감시 메인 루프
    - main (함수): CLI 인자 파싱 및 파이카 전방 안전 감시 단독 실행 진입점
연동모듈:
    - config.py, onnx_detector.py, roi_zone.py, safety_controller.py, display_ui.py
"""

from __future__ import annotations

import argparse
import logging
import threading
import time
from typing import Callable, Optional

from .config import PiCarSafetyConfig
from .display_ui import PiCarDisplayUI
from .onnx_detector import PiCarCameraGrabber, PiCarONNXDetector
from .roi_zone import TrapezoidSafetyROI
from .safety_controller import SafetyController, SafetyStatus


class LatestFrameInferenceWorker:
    """
    클래스이름: LatestFrameInferenceWorker
    기능: 카메라 캡처·웹 스트리밍 스레드가 ONNX 추론 시간(약 70~90ms)에 가로막혀 버퍼가 밀리거나
          FPS가 한 자릿수로 급락하는 현상을 방지하기 위해, 큐 적체 없이 항상 가장 최신 프레임 1장만
          전담 추론하여 SafetyController를 갱신하는 백그라운드 워커 클래스입니다.
    주요속성:
        detector (PiCarONNXDetector): 1인칭 ONNX 객체 탐지기
        controller (SafetyController): 침입 디바운싱 및 STOP/MOVING 콜백 제어기
        smoothed_ai_fps (float): 실제 초당 ONNX 추론 완료 횟수(AI FPS)
    주요메서드:
        start / stop: 백그라운드 추론 스레드 시작 및 종료
        submit_frame: 최신 카메라 프레임 1장을 논블로킹으로 전달 (이전 미처리 프레임은 즉시 덮어씀)
    """

    def __init__(
        self,
        detector: PiCarONNXDetector,
        controller: SafetyController,
    ) -> None:
        """
        함수이름: __init__
        기능: 최신 프레임 슬롯, Condition 동기화 객체 및 추론 FPS 측정 변수를 초기화합니다.
        인자:
            detector (PiCarONNXDetector): 구동할 ONNX 객체 탐지기
            controller (SafetyController): 결과를 반영할 안전 상태 제어기
        리턴값:
            None: 반환값 없음
        """
        self.detector = detector
        self.controller = controller
        self._cond = threading.Condition()
        self._latest_frame: Optional[object] = None
        self._latest_ts: float = 0.0
        self._frame_seq: int = 0
        self._stopping: bool = False
        self._thread: Optional[threading.Thread] = None
        self.smoothed_ai_fps: float = 0.0

    def start(self) -> None:
        """
        함수이름: start
        기능: 백그라운드 데몬 추론 워커 스레드를 시작합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        if self._thread is not None:
            return
        self._stopping = False
        self._thread = threading.Thread(
            target=self._worker_loop,
            name="PiCarONNXWorker",
            daemon=True,
        )
        self._thread.start()

    def submit_frame(self, frame: object, timestamp: float) -> None:
        """
        함수이름: submit_frame
        기능: 메인 카메라 루프에서 방금 읽은 최신 프레임을 대기 없이 슬롯에 기록하고 추론 스레드를 깨웁니다.
        인자:
            frame (object): 방금 캡처된 최신 BGR 프레임
            timestamp (float): 캡처 시각 타임스탬프
        리턴값:
            None: 반환값 없음
        """
        with self._cond:
            self._latest_frame = frame
            self._latest_ts = timestamp
            self._frame_seq += 1
            self._cond.notify()

    def _worker_loop(self) -> None:
        """
        함수이름: _worker_loop
        기능: 최신 프레임이 도착할 때마다 ONNX 추론과 SafetyController 갱신을 연속 수행하고 AI FPS를 계산합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        last_processed_seq = 0
        prev_done_perf: Optional[float] = None

        while True:
            with self._cond:
                while not self._stopping and self._frame_seq == last_processed_seq:
                    self._cond.wait(timeout=0.5)
                if self._stopping:
                    break
                frame = self._latest_frame
                ts = self._latest_ts
                last_processed_seq = self._frame_seq

            if frame is None:
                continue

            detections = self.detector.detect(frame)
            self.controller.update(detections, timestamp=ts)

            now_perf = time.perf_counter()
            if prev_done_perf is not None:
                dt = max(1e-4, now_perf - prev_done_perf)
                inst = 1.0 / dt
                self.smoothed_ai_fps = (
                    inst
                    if self.smoothed_ai_fps <= 0.0
                    else (0.8 * self.smoothed_ai_fps + 0.2 * inst)
                )
            prev_done_perf = now_perf

    def stop(self) -> None:
        """
        함수이름: stop
        기능: 백그라운드 추론 스레드에 종료 신호를 보내고 안전하게 합류(join)합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        with self._cond:
            self._stopping = True
            self._cond.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None


def run_safety_pipeline(
    config: PiCarSafetyConfig,
    grabber: Optional[PiCarCameraGrabber] = None,
    detector: Optional[PiCarONNXDetector] = None,
    controller: Optional[SafetyController] = None,
    on_stop: Optional[Callable[[SafetyStatus], None]] = None,
    on_clear: Optional[Callable[[SafetyStatus], None]] = None,
) -> SafetyController:
    """
    함수이름: run_safety_pipeline
    기능: 파이카 전방 감시 4단계 파이프라인을 구동합니다. 기본 비동기 모드(async_inference=True)에서는
          카메라·웹 스트리밍 루프와 최신 프레임 추론 워커를 분리하여 버퍼 지연과 FPS 급락을 방지합니다.
    인자:
        config (PiCarSafetyConfig): 파이카 해상도(640x480), 사다리꼴 비율, ONNX/웹/디스플레이 설정 객체
        grabber (Optional[PiCarCameraGrabber]): 외부 주입 카메라 캡처기 (None이면 기본 생성)
        detector (Optional[PiCarONNXDetector]): 외부 주입 ONNX 추론기 (None이면 기본 생성)
        controller (Optional[SafetyController]): 외부 공유 SafetyController 인스턴스 (None이면 기본 생성)
        on_stop (Optional[Callable[[SafetyStatus], None]]): 침입 정지("STOP") 전환 시 호출할 모터 정지 콜백
        on_clear (Optional[Callable[[SafetyStatus], None]]): 침입 해제("MOVING") 복귀 시 호출할 모터 재개 콜백
    리턴값:
        SafetyController: 실행에 사용된 안전 상태 제어기 인스턴스
    """
    config.validate()
    roi = TrapezoidSafetyROI(config)
    active_detector = detector or PiCarONNXDetector(config)
    active_grabber = grabber or PiCarCameraGrabber(config)
    active_controller = controller or SafetyController(
        config=config,
        roi=roi,
        on_stop=on_stop,
        on_clear=on_clear,
    )
    ui = PiCarDisplayUI(config=config, roi=active_controller.roi)
    worker: Optional[LatestFrameInferenceWorker] = None
    if config.async_inference:
        worker = LatestFrameInferenceWorker(active_detector, active_controller)
        worker.start()

    try:
        while True:
            # [1단계] 파이카 전방 파이카메라 프레임 캡처 (640x480 BGR)
            frame = active_grabber.read_frame()
            if frame is None:
                break
            ts = time.time()

            if worker is not None:
                # [2~3단계: 비동기 모드] 최신 프레임만 워커에 전달하고 가장 최근 판정 스냅샷 조회
                worker.submit_frame(frame, ts)
                status = active_controller.latest_status
                ai_fps: Optional[float] = worker.smoothed_ai_fps
            else:
                # [2~3단계: 동기 모드] 단일 프레임 즉시 추론 및 사다리꼴 침입 판정
                detections = active_detector.detect(frame)
                status = active_controller.update(detections, timestamp=ts)
                ai_fps = None

            # [4단계] 웹 브라우저 스트림(8000포트) 및 로컬 디스플레이 출력
            _, should_quit = ui.render(frame=frame, status=status, ai_fps=ai_fps)
            if should_quit:
                break
    finally:
        if worker is not None:
            worker.stop()
        active_grabber.close()
        ui.close()

    return active_controller


def main() -> None:
    """
    함수이름: main
    기능: 커맨드라인 옵션(카메라 소스, 신뢰도, 웹 포트, 동기/비동기 모드 등)을 읽어 파이카 전방 안전 감시 루프를 실행합니다.
    인자:
        없음
    리턴값:
        None: 반환값 없음
    """
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    parser = argparse.ArgumentParser(
        description="파이카(AGV) 1인칭 전방 추론·긴급정지·웹 라이브 스트리밍(8000포트) 모듈"
    )
    parser.add_argument(
        "--source",
        default=None,
        help="테스트용 영상/이미지 경로 또는 카메라 번호 (미지정 시 Picamera2 우선 자동 연결)",
    )
    parser.add_argument(
        "--conf",
        type=float,
        default=None,
        help="ONNX 객체 탐지 신뢰도 임계값 (기본: 0.40)",
    )
    parser.add_argument(
        "--threads",
        type=int,
        default=None,
        help="ONNX CPU 스레드 수 (기본: 3)",
    )
    parser.add_argument(
        "--sync",
        action="store_true",
        help="비동기 워커 대신 프레임별 직렬 동기 추론 모드로 실행할 때 지정",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=None,
        help="웹 브라우저 라이브 스트리밍 포트 번호 (기본: 8000)",
    )
    parser.add_argument(
        "--no-web",
        action="store_true",
        help="내장 웹 스트리밍 서버를 끄고 실행할 때 지정",
    )
    parser.add_argument(
        "--display",
        action="store_true",
        help="파이카에 직접 연결된 로컬 모니터 창(cv2.imshow)도 함께 띄울 때 지정",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="로컬 모니터 창 없이 실행할 때 지정 (웹 스트리밍은 유지)",
    )
    parser.add_argument(
        "--record",
        action="store_true",
        help="실시간 화면을 logs/ 폴더 아래 mp4 영상으로도 함께 녹화할 때 지정",
    )
    args = parser.parse_args()

    cfg = PiCarSafetyConfig()
    if args.source is not None:
        cfg.camera_backend = "OPENCV"
        if str(args.source).isdigit():
            cfg.camera_index = int(args.source)
        else:
            cfg.camera_index = str(args.source)
            cfg.async_inference = False
    if args.conf is not None:
        cfg.onnx_conf_threshold = float(args.conf)
    if args.threads is not None:
        cfg.onnx_intra_threads = int(args.threads)
    if args.sync:
        cfg.async_inference = False
    if args.port is not None:
        cfg.web_stream_port = int(args.port)
    if args.no_web:
        cfg.web_stream_enabled = False
    if args.display:
        cfg.display_enabled = True
    if args.headless:
        cfg.display_enabled = False
    if args.record:
        cfg.record_video = True

    run_safety_pipeline(config=cfg)


if __name__ == "__main__":
    main()
