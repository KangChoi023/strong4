"""
모듈이름: config.py
역할: QA 튜닝용 하이퍼파라미터, 3x4 그리드 좌표, ROI 모드, 링버퍼 주기, MQTT 브로커 및 녹화 설정을 한곳에서 집중 관리합니다.
주요구성:
    - 모듈 상수 (GRID_ROWS, START_NODE, DETOUR_THRESHOLD, RING_BUFFER_SIZE 등): 기본 설정 상수 정의
    - ControlConfig (데이터클래스): 인스턴스별 독립 설정 주입 및 유효성 검증을 지원하는 설정 구조체
연동모듈:
    - control_logic 내 전 모듈에서 설정 참조용으로 임포트
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Optional, Tuple, Union

# ============================================================================
# [상수구역 1] 맵 그리드 규격 및 출발/목적지 기본 설정
# - GRID_ROWS / GRID_COLS (int): 그리드 행(3) 및 열(4) 크기
# - START_NODE / GOAL_NODE (str): 고정 출발지("N1") 및 고정 목적지("N12") 노드 ID
# - INIT_HEADING (str): 출발 직전 파이카 차체 정면 방향 ("N" | "S" | "E" | "W")
# - NODE_COORDS (Dict[str, Tuple[int, int]]): 12개 각 노드의 (행, 열) 격자 좌표 매핑
# ============================================================================
GRID_ROWS: int = 3
GRID_COLS: int = 4

START_NODE: str = "N1"
GOAL_NODE: str = "N12"
INIT_HEADING: str = "S"

NODE_COORDS: Dict[str, Tuple[int, int]] = {
    "N1": (0, 0), "N2": (0, 1), "N3": (0, 2), "N4": (0, 3),
    "N5": (1, 0), "N6": (1, 1), "N7": (1, 2), "N8": (1, 3),
    "N9": (2, 0), "N10": (2, 1), "N11": (2, 2), "N12": (2, 3),
}

# ============================================================================
# [상수구역 2] 경로 탐색 및 FSM 상태 전이 튜닝 파라미터
# - DETOUR_THRESHOLD (int): 기존 잔여 경로 대비 이 값 이상 섹터 수가 늘어날 때만 DETOUR_WAIT 진입 (기본: 2)
# - ISOLATED_RETREAT_TO_START (bool): 완전 고립 시 동작 정책
#     * False (기본, (a)안): 직전 통과 교차로까지만 후진 정지 후 대기 (경로 개방 시 추가 후진 자동 수행)
#     * True ((b)안): 정지 포화 시마다 출발지(N1)까지 한 칸씩 단계적 후진 반복
# ============================================================================
DETOUR_THRESHOLD: int = 2
ISOLATED_RETREAT_TO_START: bool = False

# ============================================================================
# [상수구역 3] 비전 추론 연동, 디바운싱 및 ROI 매핑 설정
# - ROI_MODE (str): ROI 생성 모듈 선택 ("HARDCODED": 고정 픽셀 직접 매핑 | "HOMOGRAPHY": 4점 원근 자동 생성)
# - FRAME_WIDTH / FRAME_HEIGHT (int): 천장 카메라 기준 프레임 해상도 (세트장 스냅샷 기준: 1024x768)
# - OBSTACLE_ON_FRAMES (int): 장애물 연속 감지 시 BLOCKED 전환까지 필요한 프레임 수
# - OBSTACLE_OFF_FRAMES (int): 장애물 연속 미감지 시 OPEN 해제까지 필요한 프레임 수
# - BBOX_HIT_MODE (str): 장애물 바운딩 박스-ROI 중첩 판정 기준 (정팔각형/맞물림 경계 누락 방지를 위해 "CORNERS_OR_CENTER" 기본 적용)
# - AGV_LOC_ON_FRAMES (int): 비전 파이카 원거리 점프 노이즈 필터링 프레임 수 (인접 전이는 1프레임 즉시 반영)
# - AGV_VISION_LOSS_FRAMES (int): 비전 파이카 박스가 활성화된 상태에서 일시 가림 시 폴백 대기 프레임 수 (미학습 모델 사용 시에는 대기 없이 즉시 MQTT 반영)
# - MQTT_FALLBACK_ON_VISION_LOSS (bool): MQTT passed_node 기반 위치 갱신 활성화 여부
# ============================================================================
ROI_MODE: str = "HARDCODED"

FRAME_WIDTH: int = 1024
FRAME_HEIGHT: int = 768

OBSTACLE_ON_FRAMES: int = 5
OBSTACLE_OFF_FRAMES: int = 5

BBOX_HIT_MODE: str = "CORNERS_OR_CENTER"
AGV_LOC_ON_FRAMES: int = 2
AGV_VISION_LOSS_FRAMES: int = 3
MQTT_FALLBACK_ON_VISION_LOSS: bool = True

# 호모그래피 모드 전용 설정 파일 경로 및 세트장 실측 외곽 4모서리 픽셀 좌표 (N1, N4, N12, N9)
HOMOGRAPHY_CONFIG_PATH: Path = Path(__file__).resolve().parent / "roi_homography_config.json"
DEFAULT_OUTER_CORNERS: Dict[str, Tuple[float, float]] = {
    "N1": (98.0, 104.0),
    "N4": (928.0, 108.0),
    "N12": (927.0, 705.0),
    "N9": (84.0, 701.0),
}
NODE_ROI_HALF_SIZE_RATIO: float = 0.08
SECTOR_ROI_HALF_WIDTH_RATIO: float = 0.18

# ============================================================================
# [상수구역 3-2] 라즈베리파이4 파이카메라 캡처 및 ONNX Runtime 추론 설정
# - ONNX_MODEL_PATH (Path): 관제 탑뷰 INT8 동적 양자화 ONNX 가중치 파일 경로 (기본: control_logic/onnx_int8_dynamic.onnx)
# - ONNX_INPUT_SIZE (Tuple[int, int]): 모델 입력 (높이, 너비) 해상도 (모델 메타데이터 기준: 320x320)
# - ONNX_CONF_THRESHOLD / ONNX_IOU_THRESHOLD (float): 객체 탐지 최소 신뢰도 및 NMS IoU 임계값
# - ONNX_INTRA_THREADS (int): 라즈베리파이4 CPU(4코어) 연산 스레드 수
# - ONNX_CLASS_NAMES (Dict[int, str]): ONNX 모델 내장 클래스 ID -> 클래스명 매핑 사전
# - OBSTACLE_CLASS_NAMES (Tuple[str, ...]): 경로 침입 시 장애물로 판정할 대상 클래스명 목록 ("human", "box", "forklift")
# - AGV_CLASS_NAMES (Tuple[str, ...]): 파이카(AGV) 위치 추적용 클래스명 목록 (미학습 시 빈 튜플 -> MQTT 단독 추론 자동 동작)
# - CAMERA_BACKEND (str): 카메라 입력 백엔드 ("AUTO": Picamera2 우선 후 OpenCV 폴백 | "PICAMERA2" | "OPENCV")
# - CAMERA_INDEX (Union[int, str]): OpenCV VideoCapture 사용 시 장치 번호(0) 또는 테스트 동영상 파일 경로
# - CAMERA_FLIP_CODE (Optional[int]): 카메라 반전 옵션 (None: 원본 그대로 사용 | -1: 180도 | 0: 상하 | 1: 좌우)
# ============================================================================
ONNX_MODEL_PATH: Path = (
    Path(__file__).resolve().parent / "onnx_int8_static_nodecode.onnx"
)
ONNX_INPUT_SIZE: Tuple[int, int] = (320, 320)
ONNX_CONF_THRESHOLD: float = 0.40
ONNX_IOU_THRESHOLD: float = 0.45
ONNX_INTRA_THREADS: int = 4

ONNX_CLASS_NAMES: Dict[int, str] = {
    0: "human",
    1: "box",
    2: "pallet",
    3: "forklift",
    4: "obstacle",
    5: "agv"
}
OBSTACLE_CLASS_NAMES: Tuple[str, ...] = ("agv", "box", "forklift")
AGV_CLASS_NAMES: Tuple[str, ...] = ()

CAMERA_BACKEND: str = "AUTO"
CAMERA_INDEX: Union[int, str] = 0
CAMERA_FLIP_CODE: Optional[int] = None

# ============================================================================
# [상수구역 4] 링버퍼 및 파이카 통신 상태 감시 파라미터
# - RING_BUFFER_SIZE (int): 정지 포화(STOP_SATURATED) 및 통신 두절(DISCONNECTED) 판정용 슬롯 수 (권장: 3~5)
#     v0.7 통합 시 5로 변경 (0.2초 x 5칸 = 파이카 정지 후 약 1.0초 STOP 연속 시 포화)
# - STATUS_POLL_INTERVAL (float): 관제 루프에서 링버퍼를 1칸 갱신하는 주기(초)
# - COMM_TIMEOUT (float): 마지막 상태 수신 후 이 시간(초) 초과 시에만 NONE을 기록하여 발행 주기 차이를 보정
#     MQTT 규약 v0.7 C1: 1.5초 (파이카 보고 주기 0.5초의 3배). 이후 NONE 5칸이 차는 시점(약 2.5초)에 DISCONNECTED
# ============================================================================
RING_BUFFER_SIZE: int = 10
STATUS_POLL_INTERVAL: float = 0.2
COMM_TIMEOUT: float = 1.5

# ============================================================================
# [상수구역 4-1] MQTT 규약 v0.7 계획 확인(plan_id / base_node_seq / last_reject)
# - PLAN_CONFIRM_ENABLED (bool): 파이카 상태에 plan_id가 실려 오면 보낸 계획의 적용·거부·유실을 확인
#     (plan_id 필드가 없는 구버전 상태 메시지만 들어오면 자동으로 확인을 생략)
# - PLAN_ACK_TIMEOUT (float): 계획 송신 후 이 시간(초) 안에 상태의 plan_id가 바뀌지 않으면 유실로 보고 재계산 (C4: 2.5초)
# - PLAN_MAX_FAILURES (int): 거부·유실이 연속 이 횟수에 도달하면 STOP을 보내고 정지 확인(링버퍼 포화)까지 대기 (C4: 3회)
# ============================================================================
PLAN_CONFIRM_ENABLED: bool = True
PLAN_ACK_TIMEOUT: float = 2.5
PLAN_MAX_FAILURES: int = 3

# ============================================================================
# [상수구역 5] MQTT 브로커 접속 및 토픽 규격
# - MQTT_BROKER_HOST / MQTT_BROKER_PORT: Mosquitto 브로커 주소 및 포트
# - MQTT_QOS (int): 메시지 유실 방지를 위한 QoS 등급 (기본: 1)
# - TOPIC_CONTROL_CMD (str): 관제 -> 파이카 주행/정지 명령 하달 토픽 ("agv/control/cmd")
# - TOPIC_CAR_STATUS (str): 파이카 -> 관제 상태 및 통과 노드 보고 토픽 ("agv/car/status")
# ============================================================================
MQTT_BROKER_HOST: str = "127.0.0.1"
MQTT_BROKER_PORT: int = 1883
MQTT_KEEPALIVE: int = 60
MQTT_QOS: int = 1

TOPIC_CONTROL_CMD: str = "agv/control/cmd"
TOPIC_CAR_STATUS: str = "agv/car/status"

# ============================================================================
# [상수구역 6] 웹 브라우저 라이브 스트리밍(8000포트), 디버그 모니터, 주행 녹화 및 로그 디렉터리
# - WEB_STREAM_ENABLED (bool): 관제 탑뷰 MJPEG 웹 서버 구동 여부 (기본 True -> http://<관제보드_IP>:8000 접속)
# - WEB_STREAM_HOST / WEB_STREAM_PORT: 웹 서버 바인딩 호스트("0.0.0.0") 및 포트(live_cam.py 호환 8000)
# - WEB_JPEG_QUALITY / WEB_MAX_FPS: JPEG 압축 품질(65) 및 최대 웹 송출 FPS(5.0 -> 관제 추론·판단 성능 최우선 보장)
# - DISPLAY_ENABLED (bool): 실시간 로컬 OpenCV 윈도우 표시 여부 (라즈베리파이 헤드리스 운용 시 False)
# - RECORD_VIDEO (bool): 주행 과정 오버레이 영상(mp4) 자동 녹화 저장 여부
# - SHOW_IDLE_ROI_WIREFRAME (bool): 개방(정상) 상태의 기본 노드/섹터 윤곽선 및 라벨 표시 여부 (기본 False: 숨김)
# - VIDEO_FPS / VIDEO_CODEC: 녹화 파일 프레임레이트 및 FourCC 코덱 문자열
# - LOG_DIR (Path): QA 로그(.log) 및 주행 녹화 영상(.mp4)이 저장될 폴더 경로
# ============================================================================
WEB_STREAM_ENABLED: bool = True
WEB_STREAM_HOST: str = "0.0.0.0"
WEB_STREAM_PORT: int = 8000
WEB_JPEG_QUALITY: int = 65
WEB_MAX_FPS: float = 5.0

DISPLAY_ENABLED: bool = False
RECORD_VIDEO: bool = False
SHOW_IDLE_ROI_WIREFRAME: bool = False
VIDEO_FPS: float = 15.0
VIDEO_CODEC: str = "mp4v"
LOG_DIR: Path = Path(__file__).resolve().parent / "logs"


@dataclass
class ControlConfig:
    """
    클래스이름: ControlConfig
    기능: 관제 시스템의 모든 하이퍼파라미터와 환경 설정을 보유하며, QA 테스트나 시뮬레이션 시
          전역 상수를 직접 수정하지 않고도 설정을 주입·검증할 수 있게 해주는 설정 데이터클래스입니다.
    주요속성:
        grid_rows / grid_cols (int): 그리드 행·열 크기
        start_node / goal_node (str): 출발지 및 목적지 노드 ID
        init_heading (str): 초기 차량 진행 방향 ("N" | "S" | "E" | "W")
        node_coords (Dict[str, Tuple[int, int]]): 노드별 (row, col) 좌표 매핑
        detour_threshold (int): 우회 대기(DETOUR_WAIT) 진입 기준 추가 섹터 수
        isolated_retreat_to_start (bool): 완전 고립 시 출발지 단계적 후진 여부
        roi_mode (str): ROI 매핑 모드 ("HARDCODED" | "HOMOGRAPHY")
        frame_width / frame_height (int): 카메라 입력 해상도
        obstacle_on_frames / obstacle_off_frames (int): 장애물 차단/해제 디바운싱 프레임 임계값
        bbox_hit_mode (str): 바운딩 박스 중첩 판정 기준 모드
        agv_loc_on_frames / agv_vision_loss_frames (int): 파이카 위치 디바운싱 및 비전 소실 판정 프레임 수
        mqtt_fallback_on_vision_loss (bool): 비전 소실 시 MQTT 위치 폴백 허용 여부
        homography_config_path (Path): 호모그래피 ROI JSON 파일 경로
        default_outer_corners (Dict[str, Tuple[float, float]]): 호모그래피 기본 외곽 4모서리 좌표
        node_roi_half_size_ratio / sector_roi_half_width_ratio (float): 자동 그리드 노드/섹터 폭 비율
        onnx_model_path (Path): ONNX 추론 가중치 파일 경로
        onnx_input_size (Tuple[int, int]): ONNX 입력 텐서 (높이, 너비) 크기
        onnx_conf_threshold / onnx_iou_threshold (float): 탐지 신뢰도 임계값 및 NMS IoU 임계값
        onnx_intra_threads (int): ONNX Runtime CPU 스레드 수
        onnx_class_names (Dict[int, str]): 클래스 ID별 이름 매핑 사전
        obstacle_class_names / agv_class_names (Tuple[str, ...]): 장애물 및 파이카로 분류할 클래스명 튜플
        camera_backend (str): 카메라 캡처 백엔드 ("AUTO" | "PICAMERA2" | "OPENCV")
        camera_index (Union[int, str]): OpenCV 캡처 시 카메라 인덱스 또는 영상 경로
        camera_flip_code (Optional[int]): 카메라 프레임 반전 코드 (None이면 무변환)
        ring_buffer_size (int): 고정 링버퍼 크기
        status_poll_interval / comm_timeout (float): 링버퍼 갱신 주기(초) 및 통신 타임아웃(초)
        plan_confirm_enabled (bool): v0.7 계획 적용·거부·유실 확인 사용 여부
        plan_ack_timeout (float): 계획 미반영(유실) 판정 시간(초)
        plan_max_failures (int): 연속 실패 시 STOP 전송 기준 횟수
        mqtt_broker_host / mqtt_broker_port / mqtt_keepalive / mqtt_qos: MQTT 연결 설정
        topic_control_cmd / topic_car_status (str): 명령 송신 및 상태 수신 토픽명
        web_stream_enabled (bool): HTTP MJPEG 웹 라이브 스트리밍 활성화 여부
        web_stream_host / web_stream_port / web_jpeg_quality / web_max_fps: 웹 서버 주소, 포트(8000), 화질 및 최대 송출 FPS
        display_enabled / record_video (bool): 실시간 창 출력 여부 및 영상 파일 녹화 여부
        video_fps / video_codec / log_dir: 녹화 FPS, 코덱 및 로그 저장 디렉터리
    주요메서드:
        validate: 설정값 범위 및 형식 유효성 검증
    """

    grid_rows: int = GRID_ROWS
    grid_cols: int = GRID_COLS
    start_node: str = START_NODE
    goal_node: str = GOAL_NODE
    init_heading: str = INIT_HEADING
    node_coords: Dict[str, Tuple[int, int]] = field(
        default_factory=lambda: dict(NODE_COORDS)
    )

    detour_threshold: int = DETOUR_THRESHOLD
    isolated_retreat_to_start: bool = ISOLATED_RETREAT_TO_START

    roi_mode: str = ROI_MODE
    frame_width: int = FRAME_WIDTH
    frame_height: int = FRAME_HEIGHT
    obstacle_on_frames: int = OBSTACLE_ON_FRAMES
    obstacle_off_frames: int = OBSTACLE_OFF_FRAMES
    bbox_hit_mode: str = BBOX_HIT_MODE
    agv_loc_on_frames: int = AGV_LOC_ON_FRAMES
    agv_vision_loss_frames: int = AGV_VISION_LOSS_FRAMES
    mqtt_fallback_on_vision_loss: bool = MQTT_FALLBACK_ON_VISION_LOSS

    homography_config_path: Path = HOMOGRAPHY_CONFIG_PATH
    default_outer_corners: Dict[str, Tuple[float, float]] = field(
        default_factory=lambda: dict(DEFAULT_OUTER_CORNERS)
    )
    node_roi_half_size_ratio: float = NODE_ROI_HALF_SIZE_RATIO
    sector_roi_half_width_ratio: float = SECTOR_ROI_HALF_WIDTH_RATIO

    onnx_model_path: Path = ONNX_MODEL_PATH
    onnx_input_size: Tuple[int, int] = ONNX_INPUT_SIZE
    onnx_conf_threshold: float = ONNX_CONF_THRESHOLD
    onnx_iou_threshold: float = ONNX_IOU_THRESHOLD
    onnx_intra_threads: int = ONNX_INTRA_THREADS
    onnx_class_names: Dict[int, str] = field(
        default_factory=lambda: dict(ONNX_CLASS_NAMES)
    )
    obstacle_class_names: Tuple[str, ...] = OBSTACLE_CLASS_NAMES
    agv_class_names: Tuple[str, ...] = AGV_CLASS_NAMES
    camera_backend: str = CAMERA_BACKEND
    camera_index: Union[int, str] = CAMERA_INDEX
    camera_flip_code: Optional[int] = CAMERA_FLIP_CODE

    ring_buffer_size: int = RING_BUFFER_SIZE
    status_poll_interval: float = STATUS_POLL_INTERVAL
    comm_timeout: float = COMM_TIMEOUT
    plan_confirm_enabled: bool = PLAN_CONFIRM_ENABLED
    plan_ack_timeout: float = PLAN_ACK_TIMEOUT
    plan_max_failures: int = PLAN_MAX_FAILURES

    mqtt_broker_host: str = MQTT_BROKER_HOST
    mqtt_broker_port: int = MQTT_BROKER_PORT
    mqtt_keepalive: int = MQTT_KEEPALIVE
    mqtt_qos: int = MQTT_QOS
    topic_control_cmd: str = TOPIC_CONTROL_CMD
    topic_car_status: str = TOPIC_CAR_STATUS

    web_stream_enabled: bool = WEB_STREAM_ENABLED
    web_stream_host: str = WEB_STREAM_HOST
    web_stream_port: int = WEB_STREAM_PORT
    web_jpeg_quality: int = WEB_JPEG_QUALITY
    web_max_fps: float = WEB_MAX_FPS

    display_enabled: bool = DISPLAY_ENABLED
    record_video: bool = RECORD_VIDEO
    show_idle_roi_wireframe: bool = SHOW_IDLE_ROI_WIREFRAME
    video_fps: float = VIDEO_FPS
    video_codec: str = VIDEO_CODEC
    log_dir: Path = LOG_DIR

    def validate(self) -> None:
        """
        함수이름: validate
        기능: ControlConfig에 설정된 하이퍼파라미터 및 노드/방향/주기 값의 유효성을 검증합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음 (유효하지 않은 설정 발견 시 ValueError 발생)
        """
        if self.start_node not in self.node_coords:
            raise ValueError(f"유효하지 않은 START_NODE: {self.start_node}")
        if self.goal_node not in self.node_coords:
            raise ValueError(f"유효하지 않은 GOAL_NODE: {self.goal_node}")
        if self.init_heading not in ("N", "S", "E", "W"):
            raise ValueError(f"유효하지 않은 INIT_HEADING: {self.init_heading}")
        if self.roi_mode not in ("HARDCODED", "HOMOGRAPHY"):
            raise ValueError(f"유효하지 않은 ROI_MODE: {self.roi_mode}")
        if self.ring_buffer_size < 1:
            raise ValueError("RING_BUFFER_SIZE는 1 이상이어야 합니다.")
        if self.obstacle_on_frames < 1 or self.obstacle_off_frames < 1:
            raise ValueError("OBSTACLE_ON/OFF_FRAMES는 1 이상이어야 합니다.")
        if self.status_poll_interval <= 0 or self.comm_timeout <= 0:
            raise ValueError("주기 및 타임아웃 값은 0보다 커야 합니다.")
        if self.plan_ack_timeout <= 0 or self.plan_max_failures < 1:
            raise ValueError("PLAN_ACK_TIMEOUT은 0보다 크고 PLAN_MAX_FAILURES는 1 이상이어야 합니다.")
        if self.camera_backend not in ("AUTO", "PICAMERA2", "OPENCV"):
            raise ValueError(f"유효하지 않은 CAMERA_BACKEND: {self.camera_backend}")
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
