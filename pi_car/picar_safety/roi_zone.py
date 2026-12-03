"""
모듈이름: roi_zone.py
역할: 파이카 전방 바닥의 사다리꼴 감시 영역(Polygon ROI)을 픽셀 좌표로 생성하고,
      탐지된 객체 바운딩 박스가 감시 영역을 침입했는지 B방식(전체 영역 교차) 또는 A방식(하단 변 접지)으로 정밀 판정합니다.
주요구성:
    - DetectedObject (데이터클래스): 단일 탐지 객체의 좌표, 클래스, 신뢰도 및 감시 영역 침입 여부 구조체
    - TrapezoidSafetyROI (클래스): 정규화 사다리꼴 좌표를 프레임 해상도에 매핑하고 침입 객체를 선별하는 판정기
    - point_in_polygon / segments_intersect / bbox_intersects_polygon / bbox_bottom_hits_polygon (함수):
      2D 선분 교차 및 다각형-직사각형 완전 중첩 기하 연산 유틸리티
연동모듈:
    - config.py (PiCarSafetyConfig 참조)
    - safety_controller.py, display_ui.py (탐지 객체 침입 여부 활용)
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import List, Sequence, Tuple

from .config import PiCarSafetyConfig

Point2D = Tuple[float, float]
BBox = Tuple[float, float, float, float]


@dataclass(frozen=True)
class DetectedObject:
    """
    클래스이름: DetectedObject
    기능: ONNX 모델이 탐지한 단일 객체의 바운딩 박스, 클래스 정보, 신뢰도 및 전방 감시 영역 침입 여부를 담는 불변 데이터클래스입니다.
    주요속성:
        bbox (BBox): 원본 프레임 픽셀 기준 (x1, y1, x2, y2) 바운딩 박스
        class_id (int): 모델 클래스 정수 ID
        class_name (str): 모델 클래스 이름 (예: "human", "box", "forklift")
        confidence (float): 객체 탐지 신뢰도 점수 (0.0 ~ 1.0)
        in_roi (bool): 전방 사다리꼴 감시 영역 침입 여부
    """

    bbox: BBox
    class_id: int
    class_name: str
    confidence: float
    in_roi: bool = False


def point_in_polygon(point: Point2D, polygon: Sequence[Point2D]) -> bool:
    """
    함수이름: point_in_polygon
    기능: Ray-casting 알고리즘과 변 위 접촉 판정을 결합하여 2D 점이 다각형 내부(경계 포함)에 있는지 검사합니다.
    인자:
        point (Point2D): 검사할 (x, y) 픽셀 좌표
        polygon (Sequence[Point2D]): 다각형 꼭짓점 좌표 시퀀스
    리턴값:
        bool: 다각형 내부 또는 경계선 위에 위치하면 True, 외부이면 False
    """
    px, py = point
    n = len(polygon)
    if n < 3:
        return False

    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]

        # 선분 위 정확히 놓인 경우 내부로 인정
        if _point_on_segment(px, py, xi, yi, xj, yj):
            return True

        intersects = ((yi > py) != (yj > py)) and (
            px < (xj - xi) * (py - yi) / ((yj - yi) if (yj - yi) != 0.0 else 1e-12) + xi
        )
        if intersects:
            inside = not inside
        j = i

    return inside


def _point_on_segment(
    px: float, py: float, x1: float, y1: float, x2: float, y2: float
) -> bool:
    """
    함수이름: _point_on_segment
    기능: 점 (px, py)가 선분 (x1, y1)-(x2, y2) 위에 놓여 있는지 부동소수점 오차 범위 내에서 판별합니다.
    인자:
        px (float): 검사할 점의 x 좌표
        py (float): 검사할 점의 y 좌표
        x1 (float): 선분 시작점 x 좌표
        y1 (float): 선분 시작점 y 좌표
        x2 (float): 선분 끝점 x 좌표
        y2 (float): 선분 끝점 y 좌표
    리턴값:
        bool: 선분 위에 위치하면 True, 아니면 False
    """
    cross = abs((px - x1) * (y2 - y1) - (py - y1) * (x2 - x1))
    if cross > 1e-4:
        return False
    return (
        min(x1, x2) - 1e-6 <= px <= max(x1, x2) + 1e-6
        and min(y1, y2) - 1e-6 <= py <= max(y1, y2) + 1e-6
    )


def _ccw_orientation(a: Point2D, b: Point2D, c: Point2D) -> int:
    """
    함수이름: _ccw_orientation
    기능: 세 점 a, b, c의 외적 부호를 계산하여 반시계(1), 시계(-1), 일직선(0) 방향성을 반환합니다.
    인자:
        a (Point2D): 첫 번째 점 좌표
        b (Point2D): 두 번째 점 좌표
        c (Point2D): 세 번째 점 좌표
    리턴값:
        int: 반시계 방향이면 1, 시계 방향이면 -1, 일직선이면 0
    """
    val = (b[1] - a[1]) * (c[0] - b[0]) - (b[0] - a[0]) * (c[1] - b[1])
    if abs(val) <= 1e-6:
        return 0
    return 1 if val > 0.0 else -1


def segments_intersect(a1: Point2D, a2: Point2D, b1: Point2D, b2: Point2D) -> bool:
    """
    함수이름: segments_intersect
    기능: 두 2D 선분 a1-a2와 b1-b2가 서로 교차하거나 끝점·일직선상에서 접촉하는지 완전히 판별합니다.
    인자:
        a1 (Point2D): 첫 번째 선분의 시작점
        a2 (Point2D): 첫 번째 선분의 끝점
        b1 (Point2D): 두 번째 선분의 시작점
        b2 (Point2D): 두 번째 선분의 끝점
    리턴값:
        bool: 두 선분이 한 점이라도 공유하면 True, 전혀 만나지 않으면 False
    """
    o1 = _ccw_orientation(a1, a2, b1)
    o2 = _ccw_orientation(a1, a2, b2)
    o3 = _ccw_orientation(b1, b2, a1)
    o4 = _ccw_orientation(b1, b2, a2)

    if o1 != o2 and o3 != o4:
        return True
    if o1 == 0 and _point_on_segment(b1[0], b1[1], a1[0], a1[1], a2[0], a2[1]):
        return True
    if o2 == 0 and _point_on_segment(b2[0], b2[1], a1[0], a1[1], a2[0], a2[1]):
        return True
    if o3 == 0 and _point_on_segment(a1[0], a1[1], b1[0], b1[1], b2[0], b2[1]):
        return True
    if o4 == 0 and _point_on_segment(a2[0], a2[1], b1[0], b1[1], b2[0], b2[1]):
        return True
    return False


def bbox_intersects_polygon(bbox: BBox, polygon: Sequence[Point2D]) -> bool:
    """
    함수이름: bbox_intersects_polygon
    기능: [B방식] 바운딩 박스 직사각형 전체 영역과 감시 다각형(사다리꼴)이 조금이라도 겹치는지
          (1) 박스 꼭짓점의 다각형 포함, (2) 다각형 꼭짓점의 박스 포함, (3) 네 변과 다각형 변의 선분 교차
          3단계를 모두 검사하여 누락 없이 완전 판정합니다.
    인자:
        bbox (BBox): 검사할 바운딩 박스 (x1, y1, x2, y2)
        polygon (Sequence[Point2D]): 사다리꼴 등 다각형 꼭짓점 좌표 시퀀스
    리턴값:
        bool: 두 영역이 1픽셀이라도 겹치면 True, 완전히 분리되어 있으면 False
    """
    if len(polygon) < 3:
        return False

    x1, y1, x2, y2 = (
        min(bbox[0], bbox[2]),
        min(bbox[1], bbox[3]),
        max(bbox[0], bbox[2]),
        max(bbox[1], bbox[3]),
    )

    # 빠른 외접 AABB 사전 기각 (성능 최적화)
    poly_xs = [p[0] for p in polygon]
    poly_ys = [p[1] for p in polygon]
    if x2 < min(poly_xs) or x1 > max(poly_xs) or y2 < min(poly_ys) or y1 > max(poly_ys):
        return False

    rect_corners: Tuple[Point2D, Point2D, Point2D, Point2D] = (
        (x1, y1),
        (x2, y1),
        (x2, y2),
        (x1, y2),
    )

    # 1) 바운딩 박스의 4꼭짓점 중 하나라도 다각형 내부에 있는 경우
    for rc in rect_corners:
        if point_in_polygon(rc, polygon):
            return True

    # 2) 다각형의 꼭짓점 중 하나라도 바운딩 박스 내부에 있는 경우
    for px, py in polygon:
        if x1 <= px <= x2 and y1 <= py <= y2:
            return True

    # 3) 꼭짓점 포함 없이 가로지르는 경우를 위한 모든 변-변 교차 검사
    rect_edges = (
        (rect_corners[0], rect_corners[1]),
        (rect_corners[1], rect_corners[2]),
        (rect_corners[2], rect_corners[3]),
        (rect_corners[3], rect_corners[0]),
    )
    n = len(polygon)
    for i in range(n):
        p1 = polygon[i]
        p2 = polygon[(i + 1) % n]
        for r1, r2 in rect_edges:
            if segments_intersect(r1, r2, p1, p2):
                return True

    return False


def bbox_bottom_hits_polygon(bbox: BBox, polygon: Sequence[Point2D]) -> bool:
    """
    함수이름: bbox_bottom_hits_polygon
    기능: [A방식 옵션] 바운딩 박스의 하단 변(바닥 접지 선분: (x1, y2)-(x2, y2))이 사다리꼴 감시 영역과
          겹치거나 내부에 들어왔는지 판정합니다.
    인자:
        bbox (BBox): 검사할 바운딩 박스 (x1, y1, x2, y2)
        polygon (Sequence[Point2D]): 사다리꼴 다각형 꼭짓점 좌표 시퀀스
    리턴값:
        bool: 하단 접지 변이 다각형과 만나거나 포함되면 True, 아니면 False
    """
    x1, x2 = min(bbox[0], bbox[2]), max(bbox[0], bbox[2])
    y2 = max(bbox[1], bbox[3])
    p_left: Point2D = (x1, y2)
    p_mid: Point2D = ((x1 + x2) * 0.5, y2)
    p_right: Point2D = (x2, y2)

    if (
        point_in_polygon(p_left, polygon)
        or point_in_polygon(p_mid, polygon)
        or point_in_polygon(p_right, polygon)
    ):
        return True

    n = len(polygon)
    for i in range(n):
        if segments_intersect(p_left, p_right, polygon[i], polygon[(i + 1) % n]):
            return True
    return False


class TrapezoidSafetyROI:
    """
    클래스이름: TrapezoidSafetyROI
    기능: 설정된 정규화 사다리꼴 비율을 실제 프레임 픽셀 다각형으로 변환하고,
          탐지된 객체 목록 중 감시 영역을 침입한 객체를 판별하는 클래스입니다.
    주요속성:
        config (PiCarSafetyConfig): 해상도, 사다리꼴 꼭짓점 비율, 판정 방식 설정 객체
        polygon (Tuple[Point2D, ...]): 현재 해상도 기준으로 계산된 사다리꼴 꼭짓점 픽셀 좌표 튜플
    주요메서드:
        check_bbox: 단일 바운딩 박스의 감시 영역 침입 여부 반환
        evaluate_detections: 탐지 객체 리스트 전체에 침입 플래그를 태깅하고 침입 객체만 분리 반환
    """

    def __init__(self, config: PiCarSafetyConfig) -> None:
        """
        함수이름: __init__
        기능: 프레임 가로·세로 크기에 맞춰 정규화 사다리꼴 비율을 픽셀 다각형 좌표로 초기화합니다.
        인자:
            config (PiCarSafetyConfig): 감시 영역 비율 및 판정 모드가 담긴 설정 객체
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self.polygon: Tuple[Point2D, ...] = tuple(
            (
                round(rx * float(config.frame_width), 2),
                round(ry * float(config.frame_height), 2),
            )
            for rx, ry in config.trapezoid_ratios
        )

    def check_bbox(self, bbox: BBox) -> bool:
        """
        함수이름: check_bbox
        기능: 설정된 판정 모드(기본 B방식: BBOX_OVERLAP)에 따라 단일 바운딩 박스의 침입 여부를 판정합니다.
        인자:
            bbox (BBox): 검사할 (x1, y1, x2, y2) 바운딩 박스
        리턴값:
            bool: 감시 영역 침입 시 True, 안전 구역 밖이면 False
        """
        if self.config.roi_hit_mode == "BOTTOM_EDGE":
            return bbox_bottom_hits_polygon(bbox, self.polygon)
        return bbox_intersects_polygon(bbox, self.polygon)

    def evaluate_detections(
        self, detections: Sequence[DetectedObject]
    ) -> Tuple[List[DetectedObject], List[DetectedObject]]:
        """
        함수이름: evaluate_detections
        기능: 탐지된 객체 목록 각각에 대해 감시 영역 침입 여부(in_roi)를 기록하여 전체 목록과
              침입이 발생한 객체 목록을 함께 반환합니다.
        인자:
            detections (Sequence[DetectedObject]): ONNX 추론기가 반환한 대상 클래스 객체 시퀀스
        리턴값:
            Tuple[List[DetectedObject], List[DetectedObject]]: (in_roi가 갱신된 전체 객체 리스트, 침입 객체 리스트)
        """
        tagged_all: List[DetectedObject] = []
        intruded: List[DetectedObject] = []

        for det in detections:
            hit = self.check_bbox(det.bbox)
            updated = replace(det, in_roi=hit)
            tagged_all.append(updated)
            if hit:
                intruded.append(updated)

        return tagged_all, intruded
