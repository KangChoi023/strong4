"""
모듈이름: config.py
역할: 파이카(AGV) 온보드 1인칭 전방 감시 시스템의 카메라 해상도(640x480), 사다리꼴 ROI 비율,
      침입 판정 방식(B방식), 디바운싱, ONNX 가중치 및 실시간 디스플레이 설정을 집중 관리합니다.
주요구성:
    - 모듈 상수 (FRAME_WIDTH, DEFAULT_TRAPEZOID_RATIOS, ONNX_MODEL_PATH 등): 기본 파라미터 정의
    - PiCarSafetyConfig (데이터클래스): 인스턴스별 설정 주입 및 유효성 검증을 지원하는 설정 구조체
연동모듈:
    - picar_safety 내 전 모듈에서 공통 설정으로 임포트
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Optional, Tuple, Union

# ============================================================================
# [상수구역 1] 파이카 카메라 해상도 및 캡처 백엔드 설정
# - FRAME_WIDTH / FRAME_HEIGHT (int): 양자화 및 실시간 처리를 고려한 기본 캡처 해상도 (640x480)
# - CAMERA_BACKEND (str): 카메라 백엔드 ("AUTO": Picamera2 우선 후 OpenCV 폴백 | "PICAMERA2" | "OPENCV")
# - CAMERA_INDEX (Union[int, str]): OpenCV 사용 시 장치 인덱스(0) 또는 테스트 이미지/영상 파일 경로
# - CAMERA_FLIP_CODE (Optional[int]): 카메라 반전 코드 (None: 원본 그대로 사용 | -1: 180도 | 0: 상하 | 1: 좌우)
# ============================================================================
FRAME_WIDTH: int = 640
FRAME_HEIGHT: int = 480

CAMERA_BACKEND: str = "AUTO"
CAMERA_INDEX: Union[int, str] = 0
CAMERA_FLIP_CODE: Optional[int] = None

# ============================================================================
# [상수구역 2] 전방 사다리꼴 감시 영역(ROI) 비율 및 침입 판정 설정
# - DEFAULT_TRAPEZOID_RATIOS: 파이카뷰(640x480 환산) 실측 기반 정규화 [0.0~1.0] 4꼭짓점 (좌상, 우상, 우하, 좌하)
#     * 상하 길이: 초기 172px -> 114px(y=362~476) -> [2026-12-07] 다시 약 2/3인 76px(y=400~476)로 축소
#       (차 바로 앞 아랫변 y=476은 유지하고 윗변만 내림, 근거리 즉시 제동 구간에 더 집중)
#     * 원근 차선 기울기(빗변)를 그대로 유지해 차체 폭을 여유 있게 감싸며(하단 폭 400px, 상단 폭 316px),
#       좌측 3단 적치 구역 박스(x<=125, y<=313)와 상하·좌우 모두 안전하게 이격 배치함
# - ROI_HIT_MODE (str): 침입 판정 방식
#     * "BBOX_OVERLAP" (기본, B방식): 탐지 바운딩 박스 전체 영역과 사다리꼴 다각형이 조금이라도 겹치면 침입 판정
#     * "BOTTOM_EDGE" (A방식 옵션): 바운딩 박스 하단 변(바닥 접지면)이 사다리꼴 내부에 들어올 때만 침입 판정
# ============================================================================
DEFAULT_TRAPEZOID_RATIOS: Tuple[Tuple[float, float], ...] = (
    (130.0 / 640.0, 430.0 / 480.0),  # 좌상단: 640x480 기준 (147, 400) - 기존 좌측 빗변 (168,362)-(104,476) 위의 점
    (479.0 / 640.0, 430.0 / 480.0),  # 우상단: 640x480 기준 (463, 400) - 기존 우측 빗변 (442,362)-(504,476) 위의 점
    (636.0 / 640.0, 476.0 / 480.0),  # 우하단: 640x480 기준 (504, 476) - 차체 폭 여유 반영
    (4.0 / 640.0, 476.0 / 480.0),  # 좌하단: 640x480 기준 (104, 476)
)
ROI_HIT_MODE: str = "BBOX_OVERLAP"

# ============================================================================
# [상수구역 3] 정지("STOP") / 해제("MOVING") 디바운싱 및 후진 우회 설정
# - INTRUSION_ON_FRAMES (int): 연속 몇 프레임 침입 감지 시 "STOP" 상태로 전환할지 결정 (빠른 제동을 위해 2 권장)
# - INTRUSION_OFF_FRAMES (int): 연속 몇 프레임 미감지 시 "MOVING"(해제) 상태로 복귀할지 결정
# - BYPASS_STOP_WHEN_REVERSING (bool): 관제 명령으로 후진("B") 중일 때 전방 장애물 정지 락을 우회할지 여부
# ============================================================================
INTRUSION_ON_FRAMES: int = 2
INTRUSION_OFF_FRAMES: int = 4
BYPASS_STOP_WHEN_REVERSING: bool = True

# ============================================================================
# [상수구역 4] 1인칭 시점 INT8 ONNX 가중치 및 탐지 대상 클래스 설정
# - ONNX_MODEL_PATH (Path): PI car 폴더 내 1인칭 학습 가중치 (기본: onnx_int8_static_nodecode.onnx)
# - ONNX_INPUT_SIZE (Tuple[int, int]): 모델 입력 (높이, 너비) 크기 (320x320)
# - ONNX_CONF_THRESHOLD / ONNX_IOU_THRESHOLD (float): 신뢰도 임계값 및 클래스별 NMS IoU 임계값
# - ONNX_INTRA_THREADS (int): 파이카 보드 CPU 연산 스레드 수 (4코어 중 1코어는 카메라/웹/통신용 여유로 남겨 경합 및 발열 스로틀링 방지)
# - ASYNC_INFERENCE (bool): 최신 프레임 전용 비동기 추론 워커 사용 여부 (카메라 버퍼 밀림 및 웹 스트리밍 FPS 급락 방지)
# - ONNX_CLASS_NAMES (Dict[int, str]): 가중치 내장 클래스 ID -> 클래스명 사전
# - STOP_TARGET_CLASSES (Tuple[str, ...]): 감시 영역 침입 시 정지를 유발할 대상 클래스 ("human", "box", "forklift")
# ============================================================================
ONNX_MODEL_PATH: Path = (
    Path(__file__).resolve().parent.parent / "onnx_int8_static_nodecode_pct.onnx"
)
ONNX_INPUT_SIZE: Tuple[int, int] = (320, 320)
ONNX_CONF_THRESHOLD: float = 0.65
ONNX_IOU_THRESHOLD: float = 0.45
ONNX_INTRA_THREADS: int = 3
ASYNC_INFERENCE: bool = True

ONNX_CLASS_NAMES: Dict[int, str] = {
    0: "human",
    1: "box",
    2: "pallet",
    3: "forklift",
    4: "obstacle",
}
STOP_TARGET_CLASSES: Tuple[str, ...] = ("human", "box", "forklift")

# ============================================================================
# [상수구역 5] 웹 브라우저 라이브 스트리밍(8000번 포트), 로컬 디스플레이 및 녹화 설정
# - WEB_STREAM_ENABLED (bool): 파이카 내장 MJPEG 웹 서버 구동 여부 (단독 테스트 및 무선 시연용 기본 True)
# - WEB_STREAM_HOST / WEB_STREAM_PORT: 웹 스트리밍 바인딩 호스트("0.0.0.0") 및 포트(live_cam.py 호환 8000)
# - WEB_JPEG_QUALITY (int): 웹 전송용 JPEG 압축 품질 (1~100, 기본 65로 인코딩 부하 및 무선 대역폭 절감)
# - WEB_MAX_FPS (float): 웹 브라우저 송출 최대 프레임 제한 (기본 5.0 FPS -> 보드 내부 추론·정지 신호 성능에 CPU 최우선 배분)
# - DISPLAY_ENABLED (bool): 파이카에 직접 연결된 로컬 모니터(HDMI/X11) 창 출력 여부 (기본 False: 웹 확인 우선, --display로 활성화 가능)
# - WINDOW_NAME (str): 로컬 OpenCV 모니터 윈도우 제목
# - RECORD_VIDEO (bool): 주행 전방 화면 mp4 녹화 여부 (기본 False)
# - VIDEO_FPS / VIDEO_CODEC / LOG_DIR: 선택적 녹화 시 사용할 FPS, 코덱 및 저장 폴더
# ============================================================================
WEB_STREAM_ENABLED: bool = True
WEB_STREAM_HOST: str = "0.0.0.0"
WEB_STREAM_PORT: int = 8000
WEB_JPEG_QUALITY: int = 65
WEB_MAX_FPS: float = 5.0

DISPLAY_ENABLED: bool = False
WINDOW_NAME: str = "PiCar Front Safety Monitor"
RECORD_VIDEO: bool = False
VIDEO_FPS: float = 15.0
VIDEO_CODEC: str = "mp4v"
LOG_DIR: Path = Path(__file__).resolve().parent.parent / "logs"


@dataclass
class PiCarSafetyConfig:
    """
    클래스이름: PiCarSafetyConfig
    기능: 파이카 전방 안전 감시, MJPEG 웹 스트리밍 및 디스플레이 모듈의 모든 설정값을 보유하고 검증하는 데이터클래스입니다.
    주요속성:
        frame_width / frame_height (int): 카메라 프레임 가로·세로 해상도 (기본 640x480)
        camera_backend (str): 카메라 캡처 백엔드 ("AUTO" | "PICAMERA2" | "OPENCV")
        camera_index (Union[int, str]): OpenCV 장치 번호 또는 영상/이미지 경로
        camera_flip_code (Optional[int]): 카메라 반전 옵션
        trapezoid_ratios (Tuple[Tuple[float, float], ...]): 사다리꼴 감시 영역 정규화 꼭짓점 튜플
        roi_hit_mode (str): 침입 판정 기준 ("BBOX_OVERLAP" | "BOTTOM_EDGE")
        intrusion_on_frames / intrusion_off_frames (int): 정지 진입 및 해제 연속 프레임 임계값
        bypass_stop_when_reversing (bool): 후진("B") 구동 중 전방 정지 우회 여부
        onnx_model_path (Path): 1인칭 ONNX 가중치 경로
        onnx_input_size (Tuple[int, int]): ONNX 입력 (높이, 너비) 해상도
        onnx_conf_threshold / onnx_iou_threshold (float): 탐지 신뢰도 및 NMS IoU 임계값
        onnx_intra_threads (int): ONNX Runtime CPU 스레드 수
        async_inference (bool): 카메라/웹 스트림과 분리된 최신 프레임 비동기 추론 워커 활성화 여부
        onnx_class_names (Dict[int, str]): 모델 전체 클래스 매핑 사전
        stop_target_classes (Tuple[str, ...]): 정지 판정 대상 클래스명 튜플
        web_stream_enabled (bool): HTTP MJPEG 웹 스트리밍 서버 활성화 여부
        web_stream_host / web_stream_port / web_jpeg_quality / web_max_fps: 웹 서버 주소, 포트(8000), 화질 및 최대 송출 FPS 제한
        display_enabled / record_video (bool): 로컬 창 표시 및 녹화 여부
        window_name / video_fps / video_codec / log_dir: 창 제목 및 녹화/로그 설정
    주요메서드:
        validate: 설정값 범위 및 형식 유효성 검증
    """

    frame_width: int = FRAME_WIDTH
    frame_height: int = FRAME_HEIGHT
    camera_backend: str = CAMERA_BACKEND
    camera_index: Union[int, str] = CAMERA_INDEX
    camera_flip_code: Optional[int] = CAMERA_FLIP_CODE

    trapezoid_ratios: Tuple[Tuple[float, float], ...] = DEFAULT_TRAPEZOID_RATIOS
    roi_hit_mode: str = ROI_HIT_MODE

    intrusion_on_frames: int = INTRUSION_ON_FRAMES
    intrusion_off_frames: int = INTRUSION_OFF_FRAMES
    bypass_stop_when_reversing: bool = BYPASS_STOP_WHEN_REVERSING

    onnx_model_path: Path = ONNX_MODEL_PATH
    onnx_input_size: Tuple[int, int] = ONNX_INPUT_SIZE
    onnx_conf_threshold: float = ONNX_CONF_THRESHOLD
    onnx_iou_threshold: float = ONNX_IOU_THRESHOLD
    onnx_intra_threads: int = ONNX_INTRA_THREADS
    async_inference: bool = ASYNC_INFERENCE
    onnx_class_names: Dict[int, str] = field(
        default_factory=lambda: dict(ONNX_CLASS_NAMES)
    )
    stop_target_classes: Tuple[str, ...] = STOP_TARGET_CLASSES

    web_stream_enabled: bool = WEB_STREAM_ENABLED
    web_stream_host: str = WEB_STREAM_HOST
    web_stream_port: int = WEB_STREAM_PORT
    web_jpeg_quality: int = WEB_JPEG_QUALITY
    web_max_fps: float = WEB_MAX_FPS

    display_enabled: bool = DISPLAY_ENABLED
    window_name: str = WINDOW_NAME
    record_video: bool = RECORD_VIDEO
    video_fps: float = VIDEO_FPS
    video_codec: str = VIDEO_CODEC
    log_dir: Path = LOG_DIR

    def validate(self) -> None:
        """
        함수이름: validate
        기능: PiCarSafetyConfig에 설정된 해상도, ROI 꼭짓점 수, 판정 모드, 임계값의 유효성을 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음 (유효하지 않은 값 발견 시 ValueError 발생)
        """
        if self.frame_width <= 0 or self.frame_height <= 0:
            raise ValueError("해상도(frame_width, frame_height)는 양수여야 합니다.")
        if len(self.trapezoid_ratios) < 3:
            raise ValueError("감시 영역 다각형은 최소 3개 이상의 꼭짓점이 필요합니다.")
        if self.roi_hit_mode not in ("BBOX_OVERLAP", "BOTTOM_EDGE"):
            raise ValueError(f"유효하지 않은 ROI_HIT_MODE: {self.roi_hit_mode}")
        if self.camera_backend not in ("AUTO", "PICAMERA2", "OPENCV"):
            raise ValueError(f"유효하지 않은 CAMERA_BACKEND: {self.camera_backend}")
        if self.intrusion_on_frames < 1 or self.intrusion_off_frames < 1:
            raise ValueError("디바운싱 프레임 수는 1 이상이어야 합니다.")
        if not (0.0 < self.onnx_conf_threshold <= 1.0):
            raise ValueError("ONNX_CONF_THRESHOLD는 (0, 1] 범위여야 합니다.")
        if not (0.0 < self.onnx_iou_threshold <= 1.0):
            raise ValueError("ONNX_IOU_THRESHOLD는 (0, 1] 범위여야 합니다.")
        if not (0 <= self.web_stream_port <= 65535):
            raise ValueError("WEB_STREAM_PORT는 0~65535 범위여야 합니다.")
        if not (1 <= self.web_jpeg_quality <= 100):
            raise ValueError("WEB_JPEG_QUALITY는 1~100 범위여야 합니다.")
        if self.web_max_fps <= 0.0:
            raise ValueError("WEB_MAX_FPS는 0보다 커야 합니다.")
