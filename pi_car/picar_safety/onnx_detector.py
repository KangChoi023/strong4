"""
모듈이름: onnx_detector.py
역할: 파이카 보드의 파이카메라(Picamera2 / OpenCV VideoCapture)에서 640x480 프레임을 받아오고,
      1인칭 시점 INT8 ONNX 가중치(onnx_int8_static_nodecode.onnx)로 경량 추론 및 NMS를 수행하여
      대상 클래스(human, box, forklift) 객체 목록(DetectedObject)을 반환합니다.
주요구성:
    - LetterboxMeta (데이터클래스): 640x480 원본과 320x320 모델 입력 간 비율·패딩 복원 메타데이터
    - PiCarONNXDetector (클래스): onnxruntime 세션 구동, 전처리, 후처리 및 대상 클래스 필터링 수행기
    - PiCarCameraGrabber (클래스): Picamera2(RGB888->BGR) 우선 및 OpenCV 폴백 프레임 캡처기
    - compute_letterbox_meta / parse_onnx_names_metadata / resolve_target_class_ids /
      compute_iou / nms_boxes / decode_yolo_detections (함수): 전처리·후처리 순수 연산 유틸리티
연동모듈:
    - config.py (PiCarSafetyConfig 참조)
    - roi_zone.py (DetectedObject, BBox 참조)
"""

from __future__ import annotations

import ast
from dataclasses import dataclass
import logging
from typing import Dict, List, Optional, Sequence, Set, Tuple

from .config import PiCarSafetyConfig
from .roi_zone import BBox, DetectedObject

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
    기능: 카메라 원본 해상도(640x480)를 모델 입력 해상도(320x320)로 비율 유지 리사이즈할 때의
          축소 배율과 상하좌우 회색 패딩 픽셀 수를 저장하는 불변 데이터클래스입니다.
    주요속성:
        orig_w (int): 원본 영상 가로 픽셀 크기
        orig_h (int): 원본 영상 세로 픽셀 크기
        inp_w (int): 모델 입력 가로 픽셀 크기
        inp_h (int): 모델 입력 세로 크기
        new_w (int): 비율 유지 리사이즈된 내부 영상 가로 크기
        new_h (int): 비율 유지 리사이즈된 내부 영상 세로 크기
        scale (float): 원본 대비 리사이즈 배율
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
    기능: Ultralytics YOLO 표준 LetterBox 방식으로 원본(orig_w, orig_h)에서 모델 입력(inp_w, inp_h)으로
          변환할 스케일과 상하좌우 패딩 크기를 산출합니다. (640x480 -> 320x240 + 상하 40px 패딩)
    인자:
        orig_w (int): 원본 이미지 가로 크기
        orig_h (int): 원본 이미지 세로 크기
        inp_w (int): 모델 입력 가로 크기
        inp_h (int): 모델 입력 세로 크기
    리턴값:
        LetterboxMeta: 계산된 비율 및 패딩 메타데이터 객체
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
    기능: ONNX 가중치 내부 custom_metadata_map의 'names' 문자열을 파싱하여 {클래스ID: 소문자_클래스명} 사전을 반환합니다.
    인자:
        raw_names (Optional[str]): ONNX 메타데이터에서 읽은 'names' 문자열 (없으면 None)
        fallback (Dict[int, str]): 파싱 실패 또는 메타데이터 부재 시 사용할 기본 클래스 사전
    리턴값:
        Dict[int, str]: 확정된 {클래스ID: 클래스명} 매핑 사전
    """
    if not raw_names:
        return {int(k): str(v).strip().lower() for k, v in fallback.items()}
    try:
        parsed = ast.literal_eval(raw_names)
        if isinstance(parsed, dict) and parsed:
            return {int(k): str(v).strip().lower() for k, v in parsed.items()}
    except (ValueError, SyntaxError, TypeError):
        logger.warning("[PICAR-ONNX] 'names' 메타데이터 파싱 실패 -> config 기본값 사용")
    return {int(k): str(v).strip().lower() for k, v in fallback.items()}


def resolve_target_class_ids(
    class_names_map: Dict[int, str], target_names: Sequence[str]
) -> Set[int]:
    """
    함수이름: resolve_target_class_ids
    기능: 전체 클래스 사전에서 정지 감시 대상 클래스명(예: human, box, forklift)에 대응하는 정수 ID 집합을 반환합니다.
    인자:
        class_names_map (Dict[int, str]): 모델의 전체 {클래스ID: 클래스명} 사전
        target_names (Sequence[str]): 감시할 대상 클래스명 시퀀스
    리턴값:
        Set[int]: 대상 클래스 정수 ID 집합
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
    기능: 두 바운딩 박스 [x1, y1, x2, y2] 간의 IoU(Intersection over Union) 값을 계산합니다.
    인자:
        box_a (BBox): 첫 번째 바운딩 박스
        box_b (BBox): 두 번째 바운딩 박스
    리턴값:
        float: 두 박스의 IoU 비율 (0.0 ~ 1.0)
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
    기능: 신뢰도 내림차순으로 겹치는 중복 박스를 억제하는 비최대 억제(NMS)를 수행합니다.
    인자:
        boxes (Sequence[BBox]): 후보 바운딩 박스 시퀀스
        scores (Sequence[float]): 각 후보 박스의 신뢰도 점수 시퀀스
        iou_threshold (float): 중복 제거 기준 IoU 임계값
    리턴값:
        List[int]: 유지할 박스의 원본 인덱스 리스트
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


def decode_yolo_detections(
    raw_output: object,
    meta: LetterboxMeta,
    conf_threshold: float,
    iou_threshold: float,
    target_class_ids: Set[int],
    class_names_map: Dict[int, str],
) -> List[DetectedObject]:
    """
    함수이름: decode_yolo_detections
    기능: YOLO ONNX 출력 텐서([1, 9, 2100] 또는 End2End [1, N, 6])를 디코딩하여
          원본 프레임(640x480) 좌표로 복원하고 클래스별 NMS를 적용한 DetectedObject 리스트를 반환합니다.
    인자:
        raw_output (object): ONNX 추론 첫 번째 출력 텐서(ndarray 또는 중첩 시퀀스)
        meta (LetterboxMeta): Letterbox 스케일 및 패딩 복원 메타데이터
        conf_threshold (float): 최소 신뢰도 임계값
        iou_threshold (float): 클래스별 NMS IoU 임계값
        target_class_ids (Set[int]): 정지 감시 대상 클래스 ID 집합 (예: {0, 1, 3})
        class_names_map (Dict[int, str]): 클래스 ID -> 클래스명 매핑 사전
    리턴값:
        List[DetectedObject]: NMS를 통과한 대상 클래스 탐지 객체 리스트
    """
    if not target_class_ids:
        return []

    expected_ch = (4 + len(class_names_map)) if class_names_map else None
    candidates_by_cls: Dict[int, List[Tuple[BBox, float]]] = {}

    if _HAS_NUMPY and isinstance(raw_output, np.ndarray):
        arr = raw_output
        if arr.ndim == 3 and arr.shape[0] == 1:
            arr = arr[0]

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
                if score < conf_threshold or cid not in target_class_ids:
                    continue
                x1 = max(0.0, min(float(meta.orig_w), (float(row[0]) - meta.pad_left) / meta.scale))
                y1 = max(0.0, min(float(meta.orig_h), (float(row[1]) - meta.pad_top) / meta.scale))
                x2 = max(0.0, min(float(meta.orig_w), (float(row[2]) - meta.pad_left) / meta.scale))
                y2 = max(0.0, min(float(meta.orig_h), (float(row[3]) - meta.pad_top) / meta.scale))
                if x2 > x1 and y2 > y1:
                    candidates_by_cls.setdefault(cid, []).append(
                        ((round(x1, 2), round(y1, 2), round(x2, 2), round(y2, 2)), score)
                    )
        else:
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
                    if cid not in target_class_ids:
                        continue
                    cx, cy, bw, bh = (
                        float(filtered_boxes[i, 0]),
                        float(filtered_boxes[i, 1]),
                        float(filtered_boxes[i, 2]),
                        float(filtered_boxes[i, 3]),
                    )
                    x1 = max(0.0, min(float(meta.orig_w), (cx - bw * 0.5 - meta.pad_left) / meta.scale))
                    y1 = max(0.0, min(float(meta.orig_h), (cy - bh * 0.5 - meta.pad_top) / meta.scale))
                    x2 = max(0.0, min(float(meta.orig_w), (cx + bw * 0.5 - meta.pad_left) / meta.scale))
                    y2 = max(0.0, min(float(meta.orig_h), (cy + bh * 0.5 - meta.pad_top) / meta.scale))
                    if x2 > x1 and y2 > y1:
                        candidates_by_cls.setdefault(cid, []).append(
                            ((round(x1, 2), round(y1, 2), round(x2, 2), round(y2, 2)), float(filtered_scores[i]))
                        )
    else:
        seq = raw_output[0] if isinstance(raw_output, (list, tuple)) and len(raw_output) == 1 else raw_output  # type: ignore[index]
        if isinstance(seq, (list, tuple)) and seq:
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
                if score < conf_threshold or cid not in target_class_ids:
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

    results: List[DetectedObject] = []
    for cid, items in candidates_by_cls.items():
        boxes = [b for b, _ in items]
        scores = [s for _, s in items]
        keep_indices = nms_boxes(boxes, scores, iou_threshold)
        cname = class_names_map.get(cid, f"cls_{cid}")
        for idx in keep_indices:
            results.append(
                DetectedObject(
                    bbox=boxes[idx],
                    class_id=cid,
                    class_name=cname,
                    confidence=round(scores[idx], 3),
                    in_roi=False,
                )
            )

    return results


class PiCarONNXDetector:
    """
    클래스이름: PiCarONNXDetector
    기능: 파이카 보드에서 1인칭 INT8 ONNX 가중치를 구동하여 매 프레임 전방의 대상 객체(human, box, forklift)를
          탐지하는 경량 객체 추론기 클래스입니다.
    주요속성:
        config (PiCarSafetyConfig): ONNX 경로, 입력 크기, 신뢰도/IoU 임계값, 대상 클래스 설정 객체
        input_name (str): 모델 입력 텐서 이름 (예: "images")
        input_size (Tuple[int, int]): 모델 입력 (높이, 너비) 해상도 (320, 320)
        class_names (Dict[int, str]): 확정된 {클래스ID: 클래스명} 매핑 사전
        target_class_ids (Set[int]): 정지 감시 대상 클래스 ID 집합
    주요메서드:
        preprocess: BGR 프레임을 (1, 3, 320, 320) float32 [0, 1] 텐서로 변환
        detect: 단일 프레임 추론 및 DetectedObject 리스트 반환
    """

    def __init__(
        self,
        config: PiCarSafetyConfig,
        session: Optional[object] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: 1인칭 ONNX 가중치를 로드하여 CPU 최적화 InferenceSession을 준비하고 대상 클래스 ID를 해석합니다.
        인자:
            config (PiCarSafetyConfig): ONNX 추론 설정이 담긴 설정 객체
            session (Optional[object]): 단위 테스트용 외부 주입 세션 (None이면 가중치 파일 직접 로드)
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self.input_size: Tuple[int, int] = config.onnx_input_size

        if session is not None:
            self._session = session
        else:
            if not _HAS_ORT:
                raise RuntimeError(
                    "onnxruntime 패키지가 설치되어 있지 않습니다. `pip install onnxruntime`을 실행하세요."
                )
            if not config.onnx_model_path.exists():
                raise FileNotFoundError(
                    f"1인칭 ONNX 가중치 파일을 찾을 수 없습니다: {config.onnx_model_path}"
                )

            sess_opts = ort.SessionOptions()
            sess_opts.intra_op_num_threads = int(config.onnx_intra_threads)
            sess_opts.inter_op_num_threads = 1
            sess_opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
            sess_opts.enable_cpu_mem_arena = True
            sess_opts.graph_optimization_level = (
                ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            )
            available = set(ort.get_available_providers())
            providers = (
                ["XnnpackExecutionProvider", "CPUExecutionProvider"]
                if "XnnpackExecutionProvider" in available
                else ["CPUExecutionProvider"]
            )
            self._session = ort.InferenceSession(
                str(config.onnx_model_path),
                sess_options=sess_opts,
                providers=providers,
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
        self.target_class_ids: Set[int] = resolve_target_class_ids(
            self.class_names, config.stop_target_classes
        )

        # 매 프레임 메모리 재할당 및 copyMakeBorder 비용을 없애기 위한 사전 할당 입력 버퍼
        self._blob_buf: Optional[object] = (
            np.full(
                (1, 3, self.input_size[0], self.input_size[1]),
                114.0 / 255.0,
                dtype=np.float32,
            )
            if _HAS_NUMPY
            else None
        )
        self._cached_pad_key: Optional[Tuple[int, int, int, int]] = None

        logger.info(
            "[PICAR-ONNX] 로드 완료 | model=%s | input=%s%s | threads=%d | target_ids=%s",
            config.onnx_model_path.name,
            self.input_name,
            self.input_size,
            config.onnx_intra_threads,
            sorted(self.target_class_ids),
        )

    def preprocess(self, bgr_frame: object) -> Tuple[object, LetterboxMeta]:
        """
        함수이름: preprocess
        기능: 사전 할당된 (1, 3, H, W) float32 버퍼의 유효 슬라이스에 리사이즈된 RGB 정규화 값만 직접 기록하여,
              불필요한 메모리 복사(copyMakeBorder·cvtColor·재할당) 없이 고속 전처리를 수행합니다.
        인자:
            bgr_frame (object): 원본 OpenCV BGR 이미지 배열
        리턴값:
            Tuple[object, LetterboxMeta]: (재사용 모델 입력 NCHW 텐서, 좌표 복원 메타데이터)
        """
        if not (_HAS_CV2 and _HAS_NUMPY) or self._blob_buf is None:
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

        pad_key = (meta.pad_top, meta.pad_bottom, meta.pad_left, meta.pad_right)
        blob = self._blob_buf  # type: ignore[assignment]
        if self._cached_pad_key != pad_key:
            blob.fill(114.0 / 255.0)  # type: ignore[attr-defined]
            self._cached_pad_key = pad_key

        y0, y1 = meta.pad_top, meta.pad_top + meta.new_h
        x0, x1 = meta.pad_left, meta.pad_left + meta.new_w
        inv255 = np.float32(1.0 / 255.0)
        np.multiply(resized[:, :, 2], inv255, out=blob[0, 0, y0:y1, x0:x1], casting="unsafe")  # type: ignore[index]
        np.multiply(resized[:, :, 1], inv255, out=blob[0, 1, y0:y1, x0:x1], casting="unsafe")  # type: ignore[index]
        np.multiply(resized[:, :, 0], inv255, out=blob[0, 2, y0:y1, x0:x1], casting="unsafe")  # type: ignore[index]
        return blob, meta

    def detect(self, bgr_frame: object) -> List[DetectedObject]:
        """
        함수이름: detect
        기능: 입력 BGR 프레임에 대해 ONNX 추론 및 NMS 후처리를 수행하여 탐지된 대상 객체 목록을 반환합니다.
        인자:
            bgr_frame (object): 카메라에서 읽은 기준 해상도(640x480) BGR 프레임
        리턴값:
            List[DetectedObject]: 탐지된 대상 객체(human, box, forklift) 리스트
        """
        blob, meta = self.preprocess(bgr_frame)
        outputs = self._session.run(None, {self.input_name: blob})  # type: ignore[attr-defined]
        return decode_yolo_detections(
            raw_output=outputs[0],
            meta=meta,
            conf_threshold=self.config.onnx_conf_threshold,
            iou_threshold=self.config.onnx_iou_threshold,
            target_class_ids=self.target_class_ids,
            class_names_map=self.class_names,
        )


class PiCarCameraGrabber:
    """
    클래스이름: PiCarCameraGrabber
    기능: 파이카에 장착된 파이카메라(Picamera2 우선, OpenCV 폴백)로부터 640x480 BGR 영상을 실시간 캡처하는 클래스입니다.
    주요속성:
        config (PiCarSafetyConfig): 카메라 해상도, 백엔드, 반전 코드 설정 객체
        active_backend (str): 실제 연결된 카메라 백엔드 이름 ("PICAMERA2" 또는 "OPENCV")
    주요메서드:
        read_frame: 다음 640x480 BGR 프레임 캡처
        close: 카메라 장치 자원 반환
    """

    def __init__(self, config: PiCarSafetyConfig) -> None:
        """
        함수이름: __init__
        기능: 설정된 백엔드에 맞춰 Picamera2(RGB888 설정 -> OpenCV BGR 배열 출력) 또는 VideoCapture를 시작합니다.
        인자:
            config (PiCarSafetyConfig): 카메라 캡처 설정 객체
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self._picam2: Optional[object] = None
        self._cv_cap: Optional[object] = None
        self.active_backend: str = ""

        want = config.camera_backend.upper()
        if want in ("AUTO", "PICAMERA2") and _HAS_PICAMERA2:
            picam = Picamera2()
            video_cfg = picam.create_video_configuration(
                main={
                    "format": "RGB888",
                    "size": (config.frame_width, config.frame_height),
                },
                buffer_count=2,
                controls={"FrameRate": 20.0},
            )
            picam.configure(video_cfg)
            picam.start()
            self._picam2 = picam
            self.active_backend = "PICAMERA2"
            logger.info(
                "[PICAR-CAM] Picamera2 시작 완료 (%dx%d)",
                config.frame_width,
                config.frame_height,
            )
            return

        if want == "PICAMERA2" and not _HAS_PICAMERA2:
            raise RuntimeError("picamera2 모듈이 설치되어 있지 않습니다.")

        if not _HAS_CV2:
            raise RuntimeError("카메라 캡처를 위해 picamera2 또는 opencv-python이 필요합니다.")

        cap = cv2.VideoCapture(config.camera_index)
        if isinstance(config.camera_index, int):
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(config.frame_width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(config.frame_height))
        if not cap.isOpened():
            raise RuntimeError(f"카메라/영상 소스를 열 수 없습니다: {config.camera_index}")

        self._cv_cap = cap
        self.active_backend = "OPENCV"
        logger.info(
            "[PICAR-CAM] OpenCV VideoCapture 시작 완료 (source=%s, %dx%d)",
            config.camera_index,
            config.frame_width,
            config.frame_height,
        )

    def read_frame(self) -> Optional[object]:
        """
        함수이름: read_frame
        기능: 카메라에서 최신 프레임을 읽어 기준 해상도(640x480) 및 반전 설정을 적용한 BGR 배열을 반환합니다.
        인자:
            없음
        리턴값:
            Optional[object]: 캡처된 BGR 프레임 배열 (종료 또는 읽기 실패 시 None)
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
        기능: 활성화된 카메라 스트림을 중지하고 하드웨어 핸들을 해제합니다.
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
                logger.warning("[PICAR-CAM] Picamera2 종료 경고: %s", exc)
            self._picam2 = None

        if self._cv_cap is not None:
            self._cv_cap.release()  # type: ignore[attr-defined]
            self._cv_cap = None
