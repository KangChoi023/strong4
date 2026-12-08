"""
모듈이름: onnx_vision_source.py
역할: 라즈베리파이4 파이카메라(Picamera2 / OpenCV VideoCapture)에서 실시간 프레임을 받아오고,
      INT8 양자화 ONNX 가중치(onnx_int8_static_nodecode.onnx)로 경량 객체 탐지를 수행하여
      관제 표준 입력 패킷(VisionInferencePacket)으로 변환·공급합니다.
주요구성:
    - LetterboxMeta (데이터클래스): 원본 해상도와 모델 입력 해상도(320x320) 간 비율·패딩 복원 메타데이터
    - ONNXObjectDetector (클래스): onnxruntime 세션 관리, 전처리(Letterbox), 후처리(NMS·좌표복원·클래스분리) 수행기
    - PiCameraFrameGrabber (클래스): Picamera2(기본) 및 cv2.VideoCapture(폴백/전환) 통합 프레임 캡처기
    - PiCameraONNXVisionSource (클래스): VisionSource 프로토콜을 구현한 카메라+ONNX 통합 비전 공급 모듈
    - compute_letterbox_meta / parse_onnx_names_metadata / resolve_target_class_ids /
      compute_iou / nms_boxes / postprocess_yolo_predictions (함수): 순수 후처리 및 기하 변환 유틸리티
연동모듈:
    - config.py (ONNX 경로, 임계값, 대상 클래스, 카메라 백엔드 참조)
    - vision_interface.py (VisionInferencePacket, VisionSource 구현)
    - main.py (기본 실전 VisionSource로 자동 연결)
"""

from __future__ import annotations

import ast
from dataclasses import dataclass
import logging
import time
from typing import Dict, List, Optional, Sequence, Set, Tuple

from .config import ControlConfig
from .roi_base import BBox
from .vision_interface import VisionInferencePacket, VisionSource

logger = logging.getLogger(__name__)

try:
    import numpy as np  # type: ignore

    _HAS_NUMPY = True
except ImportError:
    np = None
    _HAS_NUMPY = False

try:
    import cv2  # type: ignore

    _HAS_CV2 = True
except ImportError:
    cv2 = None
    _HAS_CV2 = False

try:
    import onnxruntime as ort  # type: ignore

    _HAS_ORT = True
except ImportError:
    ort = None
    _HAS_ORT = False

try:
    from picamera2 import Picamera2  # type: ignore

    _HAS_PICAMERA2 = True
except ImportError:
    Picamera2 = None
    _HAS_PICAMERA2 = False


@dataclass(frozen=True)
class LetterboxMeta:
    """
    클래스이름: LetterboxMeta
    기능: 카메라 원본 해상도(예: 1024x768)를 모델 입력 해상도(예: 320x320)로 비율 유지 리사이즈할 때
          발생하는 스케일 비율과 상하좌우 패딩 픽셀 정보를 보존하는 불변 데이터클래스입니다.
    주요속성:
        orig_w (int): 변환 전 원본 프레임 가로 픽셀 크기
        orig_h (int): 변환 전 원본 프레임 세로 픽셀 크기
        inp_w (int): ONNX 모델 입력 텐서 가로 픽셀 크기
        inp_h (int): ONNX 모델 입력 텐서 세로 픽셀 크기
        new_w (int): 비율 유지 리사이즈된 내부 유효 영상 가로 크기
        new_h (int): 비율 유지 리사이즈된 내부 유효 영상 세로 크기
        scale (float): 원본 대비 축소/확대 배율
        pad_left (int): 좌측 패딩 픽셀 수
        pad_right (int): 우측 패딩 픽셀 수
        pad_top (int): 상단 패딩 픽셀 수
        pad_bottom (int): 하단 패딩 픽셀 수
    """

    orig_w: int
    orig_h: int
    inp_w: int
    inp_h: int
    new_w: int
    new_h: int
    scale: float
    pad_left: int
    pad_right: int
    pad_top: int
    pad_bottom: int


def compute_letterbox_meta(
    orig_w: int, orig_h: int, inp_w: int, inp_h: int
) -> LetterboxMeta:
    """
    함수이름: compute_letterbox_meta
    기능: Ultralytics YOLO 표준 LetterBox 규칙과 동일하게 원본(orig_w, orig_h)에서
          목표 입력(inp_w, inp_h)으로 변환할 스케일과 상하좌우 회색 패딩 크기를 계산합니다.
    인자:
        orig_w (int): 원본 이미지 가로 크기
        orig_h (int): 원본 이미지 세로 크기
        inp_w (int): 모델 입력 가로 크기 (예: 320)
        inp_h (int): 모델 입력 세로 크기 (예: 320)
    리턴값:
        LetterboxMeta: 스케일 및 패딩 정보가 담긴 메타데이터 객체
    """
    scale = min(float(inp_w) / float(orig_w), float(inp_h) / float(orig_h))
    new_w = int(round(orig_w * scale))
    new_h = int(round(orig_h * scale))
    dw = (inp_w - new_w) / 2.0
    dh = (inp_h - new_h) / 2.0

    pad_top = int(round(dh - 0.1))
    pad_bottom = int(round(dh + 0.1))
    pad_left = int(round(dw - 0.1))
    pad_right = int(round(dw + 0.1))

    return LetterboxMeta(
        orig_w=orig_w,
        orig_h=orig_h,
        inp_w=inp_w,
        inp_h=inp_h,
        new_w=new_w,
        new_h=new_h,
        scale=scale,
        pad_left=pad_left,
        pad_right=pad_right,
        pad_top=pad_top,
        pad_bottom=pad_bottom,
    )


def parse_onnx_names_metadata(
    raw_names: Optional[str], fallback: Dict[int, str]
) -> Dict[int, str]:
    """
    함수이름: parse_onnx_names_metadata
    기능: ONNX 모델 내부 custom_metadata_map의 'names' 문자열(예: "{0: 'human', 1: 'box', ...}")을
          안전하게 파싱하여 정수 클래스 ID -> 클래스명 사전으로 반환합니다.
    인자:
        raw_names (Optional[str]): ONNX 모델 메타데이터에서 읽은 'names' 문자열 (없으면 None)
        fallback (Dict[int, str]): 메타데이터 누락 또는 파싱 실패 시 사용할 기본 클래스 사전
    리턴값:
        Dict[int, str]: 파싱된 {클래스ID: 소문자_클래스명} 매핑 사전
    """
    if not raw_names:
        return {int(k): str(v).strip().lower() for k, v in fallback.items()}
    try:
        parsed = ast.literal_eval(raw_names)
        if isinstance(parsed, dict) and parsed:
            return {int(k): str(v).strip().lower() for k, v in parsed.items()}
    except (ValueError, SyntaxError, TypeError):
        logger.warning("[ONNX] 모델 'names' 메타데이터 파싱 실패 -> config 기본값 사용")
    return {int(k): str(v).strip().lower() for k, v in fallback.items()}


def resolve_target_class_ids(
    class_names_map: Dict[int, str], target_names: Sequence[str]
) -> Set[int]:
    """
    함수이름: resolve_target_class_ids
    기능: 전체 클래스 사전({ID: 이름})에서 사용자가 지정한 대상 클래스명(예: human, box, forklift)에
          해당하는 정수 클래스 ID 집합을 대소문자 구분 없이 추출합니다.
    인자:
        class_names_map (Dict[int, str]): 모델의 전체 {클래스ID: 클래스명} 사전
        target_names (Sequence[str]): 필터링할 대상 클래스명 시퀀스
    리턴값:
        Set[int]: 매칭된 정수 클래스 ID 집합
    """
    wanted = {str(name).strip().lower() for name in target_names if str(name).strip()}
    return {
        int(cid)
        for cid, cname in class_names_map.items()
        if str(cname).strip().lower() in wanted
    }


def compute_iou(box_a: BBox, box_b: BBox) -> float:
    """
    함수이름: compute_iou
    기능: 두 바운딩 박스 [x1, y1, x2, y2] 간의 IoU(Intersection over Union) 비율을 계산합니다.
    인자:
        box_a (BBox): 첫 번째 바운딩 박스 (x1, y1, x2, y2)
        box_b (BBox): 두 번째 바운딩 박스 (x1, y1, x2, y2)
    리턴값:
        float: 0.0 이상 1.0 이하의 IoU 값
    """
    ix1 = max(box_a[0], box_b[0])
    iy1 = max(box_a[1], box_b[1])
    ix2 = min(box_a[2], box_b[2])
    iy2 = min(box_a[3], box_b[3])

    iw = max(0.0, ix2 - ix1)
    ih = max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0

    area_a = max(0.0, box_a[2] - box_a[0]) * max(0.0, box_a[3] - box_a[1])
    area_b = max(0.0, box_b[2] - box_b[0]) * max(0.0, box_b[3] - box_b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0.0 else 0.0


def nms_boxes(
    boxes: Sequence[BBox], scores: Sequence[float], iou_threshold: float
) -> List[int]:
    """
    함수이름: nms_boxes
    기능: 신뢰도 내림차순 기준으로 중복 바운딩 박스를 제거하는 비최대 억제(NMS)를 수행합니다.
    인자:
        boxes (Sequence[BBox]): 후보 바운딩 박스 시퀀스
        scores (Sequence[float]): 각 후보 박스의 클래스 신뢰도 점수 시퀀스
        iou_threshold (float): 동일 객체 중복으로 간주할 IoU 임계값
    리턴값:
        List[int]: 최종 살아남은 후보 박스의 인덱스 리스트
    """
    order = sorted(range(len(scores)), key=lambda i: scores[i], reverse=True)
    keep: List[int] = []

    while order:
        best_idx = order.pop(0)
        keep.append(best_idx)
        best_box = boxes[best_idx]
        order = [
            idx
            for idx in order
            if compute_iou(best_box, boxes[idx]) < iou_threshold
        ]

    return keep


def postprocess_yolo_predictions(
    raw_output: object,
    meta: LetterboxMeta,
    conf_threshold: float,
    iou_threshold: float,
    obstacle_class_ids: Set[int],
    agv_class_ids: Set[int],
    num_classes: Optional[int] = None,
) -> Tuple[List[BBox], List[BBox]]:
    """
    함수이름: postprocess_yolo_predictions
    기능: Ultralytics YOLO ONNX 출력 텐서(예: [1, 9, 2100] 또는 End2End [1, N, 6])를 디코딩하여
          신뢰도 필터링, 원본 해상도(1024x768) 좌표 역변환, 클래스별 NMS를 거친 뒤
          장애물(obstacle_bboxes)과 파이카(agv_bboxes) 좌표 목록으로 분리 반환합니다.
    인자:
        raw_output (object): ONNX 세션이 반환한 첫 번째 출력 배열(ndarray 또는 중첩 시퀀스)
        meta (LetterboxMeta): 전처리 시 사용된 스케일 및 패딩 복원 메타데이터
        conf_threshold (float): 최소 신뢰도 임계값
        iou_threshold (float): 클래스별 NMS IoU 임계값
        obstacle_class_ids (Set[int]): 장애물로 분류할 클래스 ID 집합 (예: {0, 1, 3})
        agv_class_ids (Set[int]): 파이카로 분류할 클래스 ID 집합 (미사용 시 빈 집합)
        num_classes (Optional[int]): 모델 전체 클래스 수 (예: 5 -> 채널 축 크기 4+5=9 판별에 활용)
    리턴값:
        Tuple[List[BBox], List[BBox]]: (장애물 BBox 리스트, 파이카 BBox 리스트)
    """
    target_ids = obstacle_class_ids | agv_class_ids
    if not target_ids:
        return [], []

    expected_ch = (4 + int(num_classes)) if num_classes is not None else None

    # (cls_id -> [(bbox, score), ...]) 형태로 후보 수집
    candidates_by_cls: Dict[int, List[Tuple[BBox, float]]] = {}

    if _HAS_NUMPY and isinstance(raw_output, np.ndarray):
        arr = raw_output
        if arr.ndim == 3 and arr.shape[0] == 1:
            arr = arr[0]

        # Case A: End-to-End NMS 내장 포맷 (N, 6) -> [x1, y1, x2, y2, score, cls_id]
        is_end2end = (
            arr.ndim == 2
            and arr.shape[1] == 6
            and arr.shape[0] <= 300
            and (expected_ch is None or arr.shape[0] != expected_ch)
        )
        if is_end2end:
            for row in arr:
                score = float(row[4])
                cid = int(round(float(row[5])))
                if score < conf_threshold or cid not in target_ids:
                    continue
                x1 = max(0.0, min(float(meta.orig_w), (float(row[0]) - meta.pad_left) / meta.scale))
                y1 = max(0.0, min(float(meta.orig_h), (float(row[1]) - meta.pad_top) / meta.scale))
                x2 = max(0.0, min(float(meta.orig_w), (float(row[2]) - meta.pad_left) / meta.scale))
                y2 = max(0.0, min(float(meta.orig_h), (float(row[3]) - meta.pad_top) / meta.scale))
                if x2 > x1 and y2 > y1:
                    candidates_by_cls.setdefault(cid, []).append(((x1, y1, x2, y2), score))
        else:
            # Case B: 표준 Ultralytics Detect 출력 (4+nc, anchors) -> (anchors, 4+nc) 전치
            should_transpose = False
            if arr.ndim == 2:
                if expected_ch is not None and arr.shape[0] == expected_ch and arr.shape[1] != expected_ch:
                    should_transpose = True
                elif expected_ch is None and arr.shape[0] < arr.shape[1]:
                    should_transpose = True
            if should_transpose:
                arr = arr.T

            if arr.ndim == 2 and arr.shape[1] >= 5:
                class_scores = arr[:, 4:]
                cls_ids = np.argmax(class_scores, axis=1)
                max_scores = class_scores[np.arange(arr.shape[0]), cls_ids]
                valid_mask = max_scores >= conf_threshold

                filtered_boxes = arr[valid_mask, :4]
                filtered_scores = max_scores[valid_mask]
                filtered_cids = cls_ids[valid_mask]

                for i in range(filtered_boxes.shape[0]):
                    cid = int(filtered_cids[i])
                    if cid not in target_ids:
                        continue
                    cx, cy, bw, bh = (
                        float(filtered_boxes[i, 0]),
                        float(filtered_boxes[i, 1]),
                        float(filtered_boxes[i, 2]),
                        float(filtered_boxes[i, 3]),
                    )
                    x1 = (cx - bw * 0.5 - meta.pad_left) / meta.scale
                    y1 = (cy - bh * 0.5 - meta.pad_top) / meta.scale
                    x2 = (cx + bw * 0.5 - meta.pad_left) / meta.scale
                    y2 = (cy + bh * 0.5 - meta.pad_top) / meta.scale

                    x1 = max(0.0, min(float(meta.orig_w), x1))
                    y1 = max(0.0, min(float(meta.orig_h), y1))
                    x2 = max(0.0, min(float(meta.orig_w), x2))
                    y2 = max(0.0, min(float(meta.orig_h), y2))
                    if x2 > x1 and y2 > y1:
                        candidates_by_cls.setdefault(cid, []).append(
                            ((round(x1, 2), round(y1, 2), round(x2, 2), round(y2, 2)), float(filtered_scores[i]))
                        )
    else:
        # 순수 파이썬 시퀀스 폴백 (numpy 미설치 환경 단위 테스트 지원)
        seq = raw_output[0] if isinstance(raw_output, (list, tuple)) and len(raw_output) == 1 else raw_output  # type: ignore[index]
        if isinstance(seq, (list, tuple)) and seq:
            # (4+nc, anchors) -> (anchors, 4+nc) 전치 여부 판별
            rows: List[Sequence[float]]
            d0 = len(seq)
            d1 = len(seq[0])  # type: ignore[arg-type]
            should_transpose_seq = (
                (expected_ch is not None and d0 == expected_ch and d1 != expected_ch)
                or (expected_ch is None and d0 < d1)
            )
            if should_transpose_seq:
                rows = [[float(seq[ch][a]) for ch in range(d0)] for a in range(d1)]  # type: ignore[index]
            else:
                rows = [[float(v) for v in r] for r in seq]  # type: ignore[union-attr]

            for r in rows:
                if len(r) < 5:
                    continue
                scores = r[4:]
                cid = max(range(len(scores)), key=lambda idx: scores[idx])
                score = scores[cid]
                if score < conf_threshold or cid not in target_ids:
                    continue
                cx, cy, bw, bh = r[0], r[1], r[2], r[3]
                x1 = max(0.0, min(float(meta.orig_w), (cx - bw * 0.5 - meta.pad_left) / meta.scale))
                y1 = max(0.0, min(float(meta.orig_h), (cy - bh * 0.5 - meta.pad_top) / meta.scale))
                x2 = max(0.0, min(float(meta.orig_w), (cx + bw * 0.5 - meta.pad_left) / meta.scale))
                y2 = max(0.0, min(float(meta.orig_h), (cy + bh * 0.5 - meta.pad_top) / meta.scale))
                if x2 > x1 and y2 > y1:
                    candidates_by_cls.setdefault(cid, []).append(
                        ((round(x1, 2), round(y1, 2), round(x2, 2), round(y2, 2)), score)
                    )

    obstacle_bboxes: List[BBox] = []
    agv_bboxes: List[BBox] = []

    for cid, items in candidates_by_cls.items():
        boxes = [b for b, _ in items]
        scores = [s for _, s in items]
        keep_indices = nms_boxes(boxes, scores, iou_threshold)
        for idx in keep_indices:
            if cid in obstacle_class_ids:
                obstacle_bboxes.append(boxes[idx])
            if cid in agv_class_ids:
                agv_bboxes.append(boxes[idx])

    return obstacle_bboxes, agv_bboxes


class ONNXObjectDetector:
    """
    클래스이름: ONNXObjectDetector
    기능: 라즈베리파이4 CPU 환경에서 onnxruntime 세션을 구동하여 입력 BGR 프레임을 320x320 Letterbox
          텐서로 전처리하고, 추론 결과를 장애물 및 파이카 바운딩 박스로 디코딩하는 경량 추론기 클래스입니다.
    주요속성:
        config (ControlConfig): ONNX 경로, 입력 해상도, 신뢰도/NMS 임계값, 대상 클래스 설정 객체
        input_name (str): ONNX 입력 텐서 이름 (예: "images")
        input_size (Tuple[int, int]): 확정된 모델 입력 (높이, 너비) 크기 (예: (320, 320))
        class_names (Dict[int, str]): 확정된 {클래스ID: 클래스명} 매핑 사전
        obstacle_class_ids (Set[int]): 장애물 판정 대상 클래스 ID 집합
        agv_class_ids (Set[int]): 파이카 위치 판정 대상 클래스 ID 집합
    주요메서드:
        preprocess: BGR 프레임을 (1, 3, H, W) float32 [0, 1] 텐서로 변환
        infer_frame: 단일 BGR 프레임 추론 및 (obstacle_bboxes, agv_bboxes) 반환
    """

    def __init__(
        self,
        config: ControlConfig,
        session: Optional[object] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: ONNX 가중치 파일을 로드하여 CPU 최적화 InferenceSession을 생성하고,
              모델 메타데이터로부터 입력 해상도와 장애물/파이카 클래스 ID 매핑을 확정합니다.
        인자:
            config (ControlConfig): ONNX 추론 설정이 포함된 관제 설정 객체
            session (Optional[object]): 테스트용 외부 주입 ONNX 세션 (None이면 파일에서 직접 로드)
        리턴값:
            None: 반환값 없음 (필수 패키지 누락 또는 가중치 파일 미존재 시 예외 발생)
        """
        self.config = config
        self.input_size: Tuple[int, int] = config.onnx_input_size

        if session is not None:
            self._session = session
        else:
            if not _HAS_ORT:
                raise RuntimeError(
                    "onnxruntime 패키지가 설치되어 있지 않습니다. "
                    "라즈베리파이4에서 `pip install onnxruntime`을 실행하세요."
                )
            if not config.onnx_model_path.exists():
                raise FileNotFoundError(
                    f"ONNX 가중치 파일을 찾을 수 없습니다: {config.onnx_model_path}"
                )

            sess_opts = ort.SessionOptions()
            sess_opts.intra_op_num_threads = int(config.onnx_intra_threads)
            sess_opts.inter_op_num_threads = 1
            sess_opts.graph_optimization_level = (
                ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            )
            self._session = ort.InferenceSession(
                str(config.onnx_model_path),
                sess_options=sess_opts,
                providers=["CPUExecutionProvider"],
            )

        inp_meta = self._session.get_inputs()[0]  # type: ignore[attr-defined]
        self.input_name: str = inp_meta.name
        shape = inp_meta.shape
        if (
            isinstance(shape, (list, tuple))
            and len(shape) == 4
            and isinstance(shape[2], int)
            and isinstance(shape[3], int)
        ):
            self.input_size = (int(shape[2]), int(shape[3]))

        raw_names: Optional[str] = None
        try:
            custom_map = self._session.get_modelmeta().custom_metadata_map  # type: ignore[attr-defined]
            raw_names = custom_map.get("names")
        except AttributeError:
            raw_names = None

        self.class_names: Dict[int, str] = parse_onnx_names_metadata(
            raw_names, config.onnx_class_names
        )
        self.obstacle_class_ids: Set[int] = resolve_target_class_ids(
            self.class_names, config.obstacle_class_names
        )
        self.agv_class_ids: Set[int] = resolve_target_class_ids(
            self.class_names, config.agv_class_names
        )

        logger.info(
            "[ONNX] 세션 준비 완료 | model=%s | input=%s%s | classes=%s | obstacle_ids=%s | agv_ids=%s",
            config.onnx_model_path.name,
            self.input_name,
            self.input_size,
            self.class_names,
            sorted(self.obstacle_class_ids),
            sorted(self.agv_class_ids),
        )

    def preprocess(self, bgr_frame: object) -> Tuple[object, LetterboxMeta]:
        """
        함수이름: preprocess
        기능: OpenCV BGR 영상을 모델 입력 크기(320x320)에 맞춰 비율 유지 리사이즈 및 (114, 114, 114) 패딩한 뒤,
              RGB 채널 변환 및 [0.0, 1.0] 정규화된 (1, 3, H, W) float32 배열로 만듭니다.
        인자:
            bgr_frame (object): 원본 OpenCV BGR 이미지 배열 (H, W, 3)
        리턴값:
            Tuple[object, LetterboxMeta]: (모델 입력용 float32 NCHW 배열, 좌표 복원용 LetterboxMeta)
        """
        if not (_HAS_CV2 and _HAS_NUMPY):
            raise RuntimeError("전처리를 위해 opencv-python 및 numpy가 필요합니다.")

        orig_h, orig_w = bgr_frame.shape[:2]  # type: ignore[attr-defined]
        inp_h, inp_w = self.input_size
        meta = compute_letterbox_meta(orig_w, orig_h, inp_w, inp_h)

        if (orig_w, orig_h) != (meta.new_w, meta.new_h):
            resized = cv2.resize(
                bgr_frame, (meta.new_w, meta.new_h), interpolation=cv2.INTER_LINEAR
            )
        else:
            resized = bgr_frame

        padded = cv2.copyMakeBorder(
            resized,
            meta.pad_top,
            meta.pad_bottom,
            meta.pad_left,
            meta.pad_right,
            cv2.BORDER_CONSTANT,
            value=(114, 114, 114),
        )
        rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB)
        chw = np.transpose(rgb, (2, 0, 1)).astype(np.float32) * (1.0 / 255.0)
        blob = np.expand_dims(np.ascontiguousarray(chw), axis=0)
        return blob, meta

    def infer_frame(self, bgr_frame: object) -> Tuple[List[BBox], List[BBox]]:
        """
        함수이름: infer_frame
        기능: 단일 BGR 프레임에 대해 ONNX 순전파 및 후처리를 수행하여 원본 프레임 좌표계 기준의
              장애물 바운딩 박스와 파이카 바운딩 박스 리스트를 반환합니다.
        인자:
            bgr_frame (object): 카메라에서 캡처한 기준 해상도(1024x768) BGR 프레임
        리턴값:
            Tuple[List[BBox], List[BBox]]: (obstacle_bboxes, agv_bboxes)
        """
        blob, meta = self.preprocess(bgr_frame)
        outputs = self._session.run(None, {self.input_name: blob})  # type: ignore[attr-defined]
        return postprocess_yolo_predictions(
            raw_output=outputs[0],
            meta=meta,
            conf_threshold=self.config.onnx_conf_threshold,
            iou_threshold=self.config.onnx_iou_threshold,
            obstacle_class_ids=self.obstacle_class_ids,
            agv_class_ids=self.agv_class_ids,
            num_classes=len(self.class_names) or None,
        )


class PiCameraFrameGrabber:
    """
    클래스이름: PiCameraFrameGrabber
    기능: 라즈베리파이4의 Picamera2(libcamera)를 우선 구동하고, 환경에 따라 OpenCV VideoCapture로도
          동일한 기준 해상도(1024x768) BGR 프레임을 공급하는 카메라 하드웨어 래퍼 클래스입니다.
    주요속성:
        config (ControlConfig): 해상도, 카메라 백엔드("AUTO"|"PICAMERA2"|"OPENCV"), 반전 설정 객체
        active_backend (str): 실제 초기화된 캡처 백엔드 이름 ("PICAMERA2" 또는 "OPENCV")
    주요메서드:
        read_frame: 다음 BGR 프레임 캡처 및 기준 해상도 정렬
        close: 카메라 장치 자원 해제
    """

    def __init__(self, config: ControlConfig) -> None:
        """
        함수이름: __init__
        기능: 설정된 백엔드 정책에 따라 Picamera2 또는 OpenCV VideoCapture 스트림을 초기화합니다.
              (Picamera2는 libcamera 규격상 format='RGB888'로 설정해야 OpenCV 표준 BGR 배열이 출력됩니다.)
        인자:
            config (ControlConfig): 카메라 해상도 및 백엔드 설정이 담긴 객체
        리턴값:
            None: 반환값 없음 (카메라 초기화 실패 시 RuntimeError 발생)
        """
        self.config = config
        self._picam2: Optional[object] = None
        self._cv_cap: Optional[object] = None
        self.active_backend: str = ""

        want = config.camera_backend.upper()
        if want in ("AUTO", "PICAMERA2") and _HAS_PICAMERA2:
            picam = Picamera2()
            # libcamera/Picamera2에서 "RGB888" 포맷은 메모리상 [B, G, R] 순서로 저장되어 OpenCV BGR과 직결됨
            video_cfg = picam.create_video_configuration(
                main={
                    "format": "RGB888",
                    "size": (config.frame_width, config.frame_height),
                }
            )
            picam.configure(video_cfg)
            picam.start()
            self._picam2 = picam
            self.active_backend = "PICAMERA2"
            logger.info(
                "[CAMERA] Picamera2 시작 완료 (%dx%d)",
                config.frame_width,
                config.frame_height,
            )
            return

        if want == "PICAMERA2" and not _HAS_PICAMERA2:
            raise RuntimeError(
                "CAMERA_BACKEND='PICAMERA2'로 지정되었으나 picamera2 모듈을 찾을 수 없습니다."
            )

        if not _HAS_CV2:
            raise RuntimeError(
                "카메라 캡처를 위해 picamera2 또는 opencv-python이 필요합니다."
            )

        cap = cv2.VideoCapture(config.camera_index)
        if isinstance(config.camera_index, int):
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(config.frame_width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(config.frame_height))
        if not cap.isOpened():
            raise RuntimeError(
                f"OpenCV 카메라/영상 소스를 열 수 없습니다: {config.camera_index}"
            )
        self._cv_cap = cap
        self.active_backend = "OPENCV"
        logger.info(
            "[CAMERA] OpenCV VideoCapture 시작 완료 (source=%s, target=%dx%d)",
            config.camera_index,
            config.frame_width,
            config.frame_height,
        )

    def read_frame(self) -> Optional[object]:
        """
        함수이름: read_frame
        기능: 활성화된 카메라 백엔드로부터 1프레임을 읽어 기준 해상도(1024x768) 및 반전 옵션을 맞춰 반환합니다.
        인자:
            없음
        리턴값:
            Optional[object]: 캡처된 OpenCV BGR 이미지 배열 (스트림 종료 또는 읽기 실패 시 None)
        """
        frame: Optional[object] = None
        if self._picam2 is not None:
            frame = self._picam2.capture_array()  # type: ignore[attr-defined]
        elif self._cv_cap is not None:
            ok, captured = self._cv_cap.read()  # type: ignore[attr-defined]
            if not ok or captured is None:
                return None
            frame = captured

        if frame is None:
            return None

        if _HAS_CV2:
            h, w = frame.shape[:2]  # type: ignore[attr-defined]
            if (w, h) != (self.config.frame_width, self.config.frame_height):
                frame = cv2.resize(
                    frame, (self.config.frame_width, self.config.frame_height)
                )
            if self.config.camera_flip_code is not None:
                frame = cv2.flip(frame, int(self.config.camera_flip_code))

        return frame

    def close(self) -> None:
        """
        함수이름: close
        기능: 열려 있는 Picamera2 또는 OpenCV VideoCapture 하드웨어 핸들을 안전하게 닫습니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        if self._picam2 is not None:
            try:
                self._picam2.stop()  # type: ignore[attr-defined]
                self._picam2.close()  # type: ignore[attr-defined]
            except Exception as exc:  # pragma: no cover
                logger.warning("[CAMERA] Picamera2 종료 중 경고: %s", exc)
            self._picam2 = None

        if self._cv_cap is not None:
            self._cv_cap.release()  # type: ignore[attr-defined]
            self._cv_cap = None


class PiCameraONNXVisionSource(VisionSource):
    """
    클래스이름: PiCameraONNXVisionSource
    기능: 라즈베리파이4 파이카메라 프레임 캡처기(PiCameraFrameGrabber)와 ONNX 추론기(ONNXObjectDetector)를
          결합하여, 관제 메인 루프가 요구하는 VisionSource 인터페이스를 제공하는 실전 비전 모듈입니다.
    주요속성:
        config (ControlConfig): 관제 및 추론 설정 객체
        grabber (PiCameraFrameGrabber): 카메라 영상 프레임 캡처 객체
        detector (ONNXObjectDetector): INT8 ONNX 객체 탐지 추론 객체
    주요메서드:
        read_inference: 프레임 캡처 후 ONNX 추론을 거쳐 VisionInferencePacket 반환
        close: 내부 카메라 스트림 자원 해제
    """

    def __init__(
        self,
        config: Optional[ControlConfig] = None,
        grabber: Optional[PiCameraFrameGrabber] = None,
        detector: Optional[ONNXObjectDetector] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: 설정(ControlConfig)을 바탕으로 ONNX 추론 세션과 파이카메라 스트림을 초기화합니다.
              (ONNX 세션을 먼저 검증·로드하여 가중치 오류 시 카메라 점유 없이 즉시 실패하도록 구성합니다.)
        인자:
            config (Optional[ControlConfig]): 관제 설정 객체 (None이면 기본 설정 로드)
            grabber (Optional[PiCameraFrameGrabber]): 테스트용 외부 주입 프레임 캡처기
            detector (Optional[ONNXObjectDetector]): 테스트용 외부 주입 ONNX 추론기
        리턴값:
            None: 반환값 없음
        """
        self.config = config or ControlConfig()
        self.detector = detector or ONNXObjectDetector(self.config)
        self.grabber = grabber or PiCameraFrameGrabber(self.config)

    def read_inference(self) -> Optional[VisionInferencePacket]:
        """
        함수이름: read_inference
        기능: 파이카메라에서 최신 프레임을 캡처하고 ONNX 가중치로 추론하여 장애물(human, box, forklift)과
              파이카 바운딩 박스가 담긴 VisionInferencePacket을 반환합니다.
        인자:
            없음
        리턴값:
            Optional[VisionInferencePacket]: 추론 완료 패킷 (카메라 스트림 종료 시 None)
        """
        frame = self.grabber.read_frame()
        if frame is None:
            return None
        ts = time.time()
        obstacle_bboxes, agv_bboxes = self.detector.infer_frame(frame)
        return VisionInferencePacket(
            frame=frame,
            obstacle_bboxes=obstacle_bboxes,
            agv_bboxes=agv_bboxes,
            timestamp=ts,
        )

    def close(self) -> None:
        """
        함수이름: close
        기능: 파이카메라 캡처 스트림을 종료하고 관련 하드웨어 자원을 반환합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        self.grabber.close()
