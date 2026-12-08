"""
모듈이름: display_ui.py
역할: 파이카 전방 카메라(640x480) 화면 위에 사다리꼴 감시 영역(안전: 초록색 / 침입: 붉은색 / 후진우회: 황색),
      탐지 객체 바운딩 박스, 실시간 상태(STOP / MOVING) 경고 배너 및 FPS를 합성하여
      8000번 포트 웹 스트리밍(live_cam 호환) 및 선택적 로컬 모니터로 동시 출력합니다.
주요구성:
    - PiCarDisplayUI (클래스): 실시간 OpenCV 오버레이 합성, MJPEG 웹 스트림 송출, 로컬 모니터 표시 및 녹화 관리기
연동모듈:
    - config.py (PiCarSafetyConfig 참조)
    - roi_zone.py (TrapezoidSafetyROI 참조)
    - safety_controller.py (SafetyStatus 참조)
    - web_streamer.py (PiCarWebStreamer 내장 구동)
"""

from __future__ import annotations

from datetime import datetime
import logging
import os
from pathlib import Path
import sys
import time
from typing import Optional, Tuple

from .config import PiCarSafetyConfig
from .roi_zone import TrapezoidSafetyROI
from .safety_controller import SafetyStatus
from .web_streamer import PiCarWebStreamer

logger = logging.getLogger(__name__)

try:
    import cv2  # type: ignore
    import numpy as np  # type: ignore

    _HAS_CV2 = True
except ImportError:
    cv2 = None
    np = None
    _HAS_CV2 = False


class PiCarDisplayUI:
    """
    클래스이름: PiCarDisplayUI
    기능: 평상시에는 사다리꼴 감시 영역을 초록색 반투명 테두리로 표시하고, 장애물 침입 시 붉은색 하이라이팅과
          상단 STOP 경고 배너로 전환하여 웹 브라우저(http://<파이카_IP>:8000) 및 로컬 모니터로 출력하는 클래스입니다.
    주요속성:
        config (PiCarSafetyConfig): 웹 스트리밍, 로컬 창 표시, 해상도 및 선택적 녹화 설정 객체
        roi (TrapezoidSafetyROI): 사다리꼴 감시 영역 픽셀 다각형 제공 객체
        web_streamer (PiCarWebStreamer): 백그라운드 MJPEG 웹 스트리밍 서버 인스턴스
        video_path (Optional[Path]): 선택적 녹화 활성화 시 저장 파일 경로
    주요메서드:
        render: 단일 프레임에 UI 오버레이 합성 후 웹 스트림 및 로컬 창 출력
        close: 웹 스트리밍 서버, 로컬 모니터 창 및 VideoWriter 안전 해제
    """

    def __init__(
        self,
        config: PiCarSafetyConfig,
        roi: TrapezoidSafetyROI,
        output_video_path: Optional[Path] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: 파이카 디스플레이 UI, 내장 MJPEG 웹 스트리밍 서버(8000번 포트), FPS 측정기를 초기화합니다.
        인자:
            config (PiCarSafetyConfig): 웹 스트리밍·디스플레이 및 해상도 설정 객체
            roi (TrapezoidSafetyROI): 사다리꼴 감시 영역 좌표 객체
            output_video_path (Optional[Path]): 녹화 시 사용할 출력 파일 경로 (None이면 자동 생성)
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self.roi = roi
        self._writer: Optional[object] = None
        self.video_path: Optional[Path] = None
        self._prev_ts: Optional[float] = None
        self._smoothed_fps: float = 0.0

        self._local_display_active: bool = bool(config.display_enabled)
        if (
            self._local_display_active
            and sys.platform.startswith("linux")
            and not os.environ.get("DISPLAY")
            and not os.environ.get("WAYLAND_DISPLAY")
        ):
            logger.warning(
                "[PICAR-UI] 연결된 로컬 모니터($DISPLAY)가 감지되지 않아 cv2.imshow를 생략하고 웹 스트리밍으로만 출력합니다."
            )
            self._local_display_active = False

        self.web_streamer = PiCarWebStreamer(config)
        self.web_streamer.start()

        if not _HAS_CV2 and (
            self._local_display_active or config.record_video or config.web_stream_enabled
        ):
            logger.warning("[PICAR-UI] OpenCV(cv2) 미설치로 화면 합성을 건너뜁니다.")
            return

        if _HAS_CV2 and config.record_video:
            config.log_dir.mkdir(parents=True, exist_ok=True)
            if output_video_path is None:
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                output_video_path = config.log_dir / f"picar_front_{stamp}.mp4"
            self.video_path = output_video_path
            fourcc = cv2.VideoWriter_fourcc(*config.video_codec)
            self._writer = cv2.VideoWriter(
                str(output_video_path),
                fourcc,
                float(config.video_fps),
                (config.frame_width, config.frame_height),
            )

    def _update_fps(self) -> float:
        """
        함수이름: _update_fps
        기능: 프레임 간 시간 간격으로 지수 이동평균 실시간 처리 FPS를 계산합니다.
        인자:
            없음
        리턴값:
            float: 현재 평활화된 FPS 수치
        """
        now = time.perf_counter()
        if self._prev_ts is not None:
            dt = max(1e-4, now - self._prev_ts)
            inst_fps = 1.0 / dt
            self._smoothed_fps = (
                inst_fps
                if self._smoothed_fps <= 0.0
                else (0.85 * self._smoothed_fps + 0.15 * inst_fps)
            )
        self._prev_ts = now
        return self._smoothed_fps

    def render(
        self,
        frame: Optional[object],
        status: SafetyStatus,
        ai_fps: Optional[float] = None,
    ) -> Tuple[Optional[object], bool]:
        """
        함수이름: render
        기능: 원본 프레임 위에 전체 화면 복사 없이 사다리꼴 바운딩 슬라이스와 상단 배너 슬라이스에만
              부분 알파 블렌딩을 적용하여 연산량을 최소화하고 웹 스트림 및 로컬 창으로 출력합니다.
        인자:
            frame (Optional[object]): 카메라 원본 BGR 프레임 (None이면 어두운 빈 캔버스 생성)
            status (SafetyStatus): SafetyController가 산출한 최신 안전 판정 스냅샷
            ai_fps (Optional[float]): 비동기 추론 워커 사용 시 별도 측정된 추론 전용 FPS (None이면 루프 FPS 표시)
        리턴값:
            Tuple[Optional[object], bool]: (오버레이 합성된 BGR 프레임, 사용자 종료 키 입력 시 True)
        """
        fps = self._update_fps()
        eff_ai_fps = round(ai_fps, 1) if ai_fps is not None else round(fps, 1)
        status_payload = {
            "car_state": status.car_state,
            "should_stop_motor": status.should_stop_motor,
            "drive_mode": status.drive_mode,
            "reverse_bypassed": status.reverse_bypassed,
            "intruding_count": len(status.intruding_objects),
            "fps": round(fps, 1),
            "ai_fps": eff_ai_fps,
        }

        if not _HAS_CV2:
            self.web_streamer.buffer.update_status(status_payload)
            return None, False

        need_draw = (
            self._local_display_active
            or (self._writer is not None)
            or self.web_streamer.should_render_frame()
        )
        if not need_draw:
            self.web_streamer.buffer.update_status(status_payload)
            return None, False

        if frame is None or not hasattr(frame, "copy"):
            canvas = np.full(
                (self.config.frame_height, self.config.frame_width, 3),
                fill_value=28,
                dtype=np.uint8,
            )
        else:
            canvas = frame.copy()  # type: ignore[attr-defined]
            if (canvas.shape[1], canvas.shape[0]) != (
                self.config.frame_width,
                self.config.frame_height,
            ):
                canvas = cv2.resize(
                    canvas, (self.config.frame_width, self.config.frame_height)
                )

        # 1. 상태별 사다리꼴 ROI 및 상단 배너 색상 결정
        if status.should_stop_motor:
            zone_fill = (25, 25, 235)
            zone_border = (0, 0, 255)
            banner_bg = (20, 20, 195)
            banner_text = (
                f"STOP  |  OBSTACLE IN ZONE ({len(status.intruding_objects)})"
            )
        elif status.reverse_bypassed:
            zone_fill = (0, 165, 245)
            zone_border = (0, 195, 255)
            banner_bg = (15, 110, 185)
            banner_text = "MOVING (REVERSE 'B')  |  FRONT STOP BYPASSED"
        else:
            zone_fill = (60, 205, 75)
            zone_border = (40, 235, 90)
            banner_bg = (20, 42, 24)
            banner_text = f"STATE: {status.car_state}  |  DRIVE: {status.drive_mode}  |  ZONE CLEAR"

        # 1-A. 사다리꼴 외접 직사각형 슬라이스에만 부분 알파 블렌딩 수행 (전체 화면 복사 제거 -> 연산 75% 절감)
        poly_pts = np.array(self.roi.polygon, dtype=np.int32)
        rx1 = max(0, int(np.min(poly_pts[:, 0])))
        ry1 = max(0, int(np.min(poly_pts[:, 1])))
        rx2 = min(self.config.frame_width, int(np.max(poly_pts[:, 0])) + 1)
        ry2 = min(self.config.frame_height, int(np.max(poly_pts[:, 1])) + 1)
        if rx2 > rx1 and ry2 > ry1:
            roi_view = canvas[ry1:ry2, rx1:rx2]
            roi_patch = roi_view.copy()
            shifted_pts = (poly_pts - np.array([rx1, ry1], dtype=np.int32)).reshape(
                (-1, 1, 2)
            )
            cv2.fillPoly(roi_patch, [shifted_pts], zone_fill)
            cv2.addWeighted(roi_patch, 0.34, roi_view, 0.66, 0, roi_view)

        # 1-B. 상단 38px 배너 슬라이스 부분 블렌딩
        banner_view = canvas[0:38, :]
        banner_patch = np.full_like(banner_view, banner_bg)
        cv2.addWeighted(banner_patch, 0.45, banner_view, 0.55, 0, banner_view)

        border_thickness = 3 if status.should_stop_motor else 2
        cv2.polylines(
            canvas,
            [poly_pts.reshape((-1, 1, 2))],
            True,
            zone_border,
            border_thickness,
            cv2.LINE_AA,
        )

        # 2. 탐지 객체 바운딩 박스 및 라벨 렌더링 (침입 객체: 붉은색 강조 / 영역 밖 객체: 얇은 청록색)
        for det in status.all_detections:
            x1, y1, x2, y2 = (
                int(det.bbox[0]),
                int(det.bbox[1]),
                int(det.bbox[2]),
                int(det.bbox[3]),
            )
            label = f"{det.class_name} {det.confidence:.2f}"
            if det.in_roi:
                box_color = (0, 0, 255)
                thickness = 2
            else:
                box_color = (200, 185, 70)
                thickness = 1

            cv2.rectangle(canvas, (x1, y1), (x2, y2), box_color, thickness)
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            ly = max(th + 6, y1)
            cv2.rectangle(
                canvas, (x1, ly - th - 6), (x1 + tw + 8, ly), box_color, -1
            )
            cv2.putText(
                canvas,
                label,
                (x1 + 4, ly - 4),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255) if det.in_roi else (15, 20, 25),
                1,
                cv2.LINE_AA,
            )

        # 3. 상단 상태 배너 텍스트 및 우측 실시간 FPS 출력
        cv2.putText(
            canvas,
            banner_text,
            (12, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            2 if status.should_stop_motor else 1,
            cv2.LINE_AA,
        )
        fps_text = (
            f"AI:{ai_fps:4.1f} CAM:{fps:4.1f}"
            if ai_fps is not None
            else f"FPS: {fps:4.1f}"
        )
        fps_x = (
            self.config.frame_width - 178
            if ai_fps is not None
            else self.config.frame_width - 102
        )
        cv2.putText(
            canvas,
            fps_text,
            (fps_x, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            (230, 245, 255),
            1,
            cv2.LINE_AA,
        )

        self.web_streamer.push_bgr_frame(canvas, status_payload=status_payload)

        if self._writer is not None:
            self._writer.write(canvas)  # type: ignore[attr-defined]

        quit_requested = False
        if self._local_display_active:
            cv2.imshow(self.config.window_name, canvas)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                quit_requested = True

        return canvas, quit_requested

    def close(self) -> None:
        """
        함수이름: close
        기능: 내장 MJPEG 웹 스트리밍 서버, VideoWriter 파일 핸들 및 로컬 OpenCV 창을 안전하게 닫습니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.web_streamer.stop()
        if self._writer is not None:
            self._writer.release()  # type: ignore[attr-defined]
            self._writer = None
        if _HAS_CV2 and self._local_display_active:
            cv2.destroyAllWindows()
