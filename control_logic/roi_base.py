"""
모듈이름: roi_base.py
역할: 12개 교차로(노드)와 17개 통로(섹터)의 다각형 ROI 공통 데이터 모델과 바운딩 박스 중첩 판정 알고리즘을 정의합니다.
주요구성:
    - PolygonROI (데이터클래스): 단일 노드 또는 섹터의 다각형 영역 정보 및 점/박스 충돌 검사
    - ROIMap (데이터클래스): 전체 29개 ROI 컬렉션 보관 및 장애물/파이카 위치 매칭
    - ROIProvider (추상클래스): 하드코딩 방식과 호모그래피 방식을 동일한 인터페이스로 교체하기 위한 추상 기반 클래스
    - make_sector_id / point_in_polygon / bbox_representative_points (함수): 기하 판정 유틸리티
연동모듈:
    - roi_hardcoded.py, roi_homography.py (ROIProvider 상속 구현)
    - map_graph.py (ROIMap을 통한 비전 바운딩 박스 매핑)
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

# ============================================================================
# [타입 별칭 정의]
# - Point2D: 이미지 평면 위 (x, y) 픽셀 좌표 튜플
# - BBox: 객체 탐지 모델이 출력하는 (x1, y1, x2, y2) 좌상단-우하단 바운딩 박스 튜플
# ============================================================================
Point2D = Tuple[float, float]
BBox = Tuple[float, float, float, float]

try:
    import cv2  # type: ignore
    import numpy as np  # type: ignore

    _HAS_CV2 = True
except ImportError:
    cv2 = None
    np = None
    _HAS_CV2 = False


def make_sector_id(node_a: str, node_b: str) -> str:
    """
    함수이름: make_sector_id
    기능: 두 인접 노드 ID를 번호 오름차순으로 정렬하여 정규화된 섹터(엣지) ID 문자열을 생성합니다.
    인자:
        node_a (str): 첫 번째 노드 ID (예: "N2")
        node_b (str): 두 번째 노드 ID (예: "N1")
    리턴값:
        str: 정규화된 섹터 ID (예: "S_N1_N2")
    """
    idx_a = int(node_a[1:])
    idx_b = int(node_b[1:])
    first, second = (node_a, node_b) if idx_a <= idx_b else (node_b, node_a)
    return f"S_{first}_{second}"


def _point_on_segment(
    px: float,
    py: float,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    eps: float = 1e-6,
) -> bool:
    """
    함수이름: _point_on_segment
    기능: 2차원 점 (px, py)가 선분 (x1, y1)-(x2, y2)의 경계선 위에 위치하는지 판정합니다.
    인자:
        px (float): 검사할 점의 X 좌표
        py (float): 검사할 점의 Y 좌표
        x1 (float): 선분 시작점 X 좌표
        y1 (float): 선분 시작점 Y 좌표
        x2 (float): 선분 끝점 X 좌표
        y2 (float): 선분 끝점 Y 좌표
        eps (float): 부동소수점 허용 오차 (기본값: 1e-6)
    리턴값:
        bool: 선분 경계 위에 위치하면 True, 아니면 False
    """
    cross = abs((px - x1) * (y2 - y1) - (py - y1) * (x2 - x1))
    seg_len = math.hypot(x2 - x1, y2 - y1)
    if seg_len < eps:
        return math.hypot(px - x1, py - y1) <= eps
    if cross / seg_len > 1e-3:
        return False
    dot = (px - x1) * (px - x2) + (py - y1) * (py - y2)
    return dot <= eps


def point_in_polygon(point: Point2D, polygon: Sequence[Point2D]) -> bool:
    """
    함수이름: point_in_polygon
    기능: 지정된 2차원 좌표가 다각형 ROI 내부 또는 경계선 위에 포함되는지 판정합니다.
          OpenCV 설치 시 cv2.pointPolygonTest를 사용하고, 미설치 시 순수 파이썬 Ray-Casting을 수행합니다.
    인자:
        point (Point2D): 검사할 (x, y) 픽셀 좌표 튜플
        polygon (Sequence[Point2D]): 다각형 꼭짓점 좌표 시퀀스
    리턴값:
        bool: 다각형 내부 또는 경계에 포함되면 True, 외부이면 False
    """
    if len(polygon) < 3:
        return False

    px, py = float(point[0]), float(point[1])

    if _HAS_CV2:
        contour = np.array(polygon, dtype=np.float32).reshape((-1, 1, 2))
        return float(cv2.pointPolygonTest(contour, (px, py), False)) >= 0.0

    inside = False
    n = len(polygon)
    x1, y1 = polygon[0]
    for i in range(1, n + 1):
        x2, y2 = polygon[i % n]
        if _point_on_segment(px, py, x1, y1, x2, y2):
            return True
        if (y1 > py) != (y2 > py):
            x_intersect = (x2 - x1) * (py - y1) / (y2 - y1 + 1e-12) + x1
            if px <= x_intersect:
                inside = not inside
        x1, y1 = x2, y2
    return inside


def bbox_representative_points(bbox: BBox, hit_mode: str = "CENTER") -> List[Point2D]:
    """
    함수이름: bbox_representative_points
    기능: 바운딩 박스에서 ROI 중첩 판정 모드(CENTER / BOTTOM_CENTER / CORNERS_OR_CENTER)에 따른 대표 좌표 목록을 추출합니다.
    인자:
        bbox (BBox): 객체 바운딩 박스 (x1, y1, x2, y2)
        hit_mode (str): 중첩 판정 기준 모드 문자열 (기본값: "CENTER")
    리턴값:
        List[Point2D]: 추출된 대표 (x, y) 좌표 리스트
    """
    x1, y1, x2, y2 = float(bbox[0]), float(bbox[1]), float(bbox[2]), float(bbox[3])
    cx = (x1 + x2) * 0.5
    cy = (y1 + y2) * 0.5

    mode = hit_mode.upper()
    if mode == "CENTER":
        return [(cx, cy)]
    if mode == "BOTTOM_CENTER":
        return [(cx, max(y1, y2))]
    if mode == "CORNERS_OR_CENTER":
        return [(cx, cy), (x1, y1), (x2, y1), (x2, y2), (x1, y2)]
    raise ValueError(f"지원하지 않는 BBOX_HIT_MODE: {hit_mode}")


@dataclass(frozen=True)
class PolygonROI:
    """
    클래스이름: PolygonROI
    기능: 단일 교차로(노드) 또는 통로(섹터)의 다각형 꼭짓점 좌표와 연결 노드 정보를 보관하고,
          특정 점이나 바운딩 박스가 해당 영역에 들어왔는지 판정하는 불변 데이터클래스입니다.
    주요속성:
        roi_id (str): ROI 고유 식별자 (노드: "N1"~"N12", 섹터: "S_N1_N2" 등)
        kind (str): 영역 구분 문자열 ("NODE" | "SECTOR")
        polygon (Tuple[Point2D, ...]): 시계/반시계 방향 다각형 꼭짓점 (x, y) 픽셀 좌표 튜플
        nodes (Tuple[str, ...]): 연결된 노드 ID 튜플 (NODE는 길이 1, SECTOR는 양 끝 노드 길이 2)
    주요메서드:
        center: 다각형 중심 좌표 반환 프로퍼티
        contains_point: 단일 좌표의 다각형 포함 여부 검사
        hits_bbox: 바운딩 박스의 다각형 중첩 여부 검사
    """

    roi_id: str
    kind: str
    polygon: Tuple[Point2D, ...]
    nodes: Tuple[str, ...]

    @property
    def center(self) -> Point2D:
        """
        함수이름: center
        기능: 다각형 ROI 꼭짓점들의 산술 평균 중심 좌표를 계산합니다.
        인자:
            없음
        리턴값:
            Point2D: ROI 중심 (cx, cy) 좌표 튜플
        """
        xs = [p[0] for p in self.polygon]
        ys = [p[1] for p in self.polygon]
        return (sum(xs) / len(xs), sum(ys) / len(ys))

    def contains_point(self, point: Point2D) -> bool:
        """
        함수이름: contains_point
        기능: 주어진 점 하나가 현재 PolygonROI 영역 내부에 포함되는지 검사합니다.
        인자:
            point (Point2D): 검사할 (x, y) 픽셀 좌표
        리턴값:
            bool: 영역 내부 포함 시 True, 아니면 False
        """
        return point_in_polygon(point, self.polygon)

    def hits_bbox(self, bbox: BBox, hit_mode: str = "CENTER") -> bool:
        """
        함수이름: hits_bbox
        기능: 바운딩 박스의 대표 좌표 중 하나라도 현재 PolygonROI 영역과 겹치는지 판정합니다.
        인자:
            bbox (BBox): 검사할 바운딩 박스 (x1, y1, x2, y2)
            hit_mode (str): 대표점 추출 기준 모드 (기본값: "CENTER")
        리턴값:
            bool: ROI와 중첩되면 True, 아니면 False
        """
        for pt in bbox_representative_points(bbox, hit_mode):
            if self.contains_point(pt):
                return True
        return False


@dataclass
class ROIMap:
    """
    클래스이름: ROIMap
    기능: 3x4 그리드 전체의 12개 교차로 ROI와 17개 섹터 ROI를 통합 보유하며,
          추론 모델이 출력한 장애물 목록 및 파이카 단일 박스의 위치 매핑을 수행하는 데이터클래스입니다.
    주요속성:
        node_rois (Dict[str, PolygonROI]): 노드 ID("N1"~"N12")를 키로 하는 교차로 PolygonROI 사전
        sector_rois (Dict[str, PolygonROI]): 섹터 ID("S_N1_N2" 등)를 키로 하는 통로 PolygonROI 사전
    주요메서드:
        find_matching_nodes: 장애물 바운딩 박스들과 겹치는 노드 ID 리스트 조회
        find_matching_sectors: 장애물 바운딩 박스들과 겹치는 섹터 ID 리스트 조회
        locate_single_bbox: 단일 차량 바운딩 박스가 속한 노드 또는 섹터 ID 판별
    """

    node_rois: Dict[str, PolygonROI]
    sector_rois: Dict[str, PolygonROI]

    def find_matching_nodes(
        self, bboxes: Iterable[BBox], hit_mode: str = "CENTER"
    ) -> List[str]:
        """
        함수이름: find_matching_nodes
        기능: 입력된 바운딩 박스 목록과 중첩되는 모든 교차로(노드) ID 목록을 탐색합니다.
        인자:
            bboxes (Iterable[BBox]): 검사할 바운딩 박스 이터러블
            hit_mode (str): 바운딩 박스 중첩 판정 모드 (기본값: "CENTER")
        리턴값:
            List[str]: 점유가 감지된 노드 ID 리스트 (예: ["N2", "N6"])
        """
        matched: List[str] = []
        bbox_list = list(bboxes)
        if not bbox_list:
            return matched
        for node_id, roi in self.node_rois.items():
            if any(roi.hits_bbox(b, hit_mode) for b in bbox_list):
                matched.append(node_id)
        return matched

    def find_matching_sectors(
        self, bboxes: Iterable[BBox], hit_mode: str = "CENTER"
    ) -> List[str]:
        """
        함수이름: find_matching_sectors
        기능: 입력된 바운딩 박스 목록과 중첩되는 모든 통로(섹터) ID 목록을 탐색합니다.
        인자:
            bboxes (Iterable[BBox]): 검사할 바운딩 박스 이터러블
            hit_mode (str): 바운딩 박스 중첩 판정 모드 (기본값: "CENTER")
        리턴값:
            List[str]: 점유가 감지된 섹터 ID 리스트 (예: ["S_N1_N2"])
        """
        matched: List[str] = []
        bbox_list = list(bboxes)
        if not bbox_list:
            return matched
        for sector_id, roi in self.sector_rois.items():
            if any(roi.hits_bbox(b, hit_mode) for b in bbox_list):
                matched.append(sector_id)
        return matched

    def locate_single_bbox(
        self, bbox: BBox, hit_mode: str = "CENTER"
    ) -> Tuple[Optional[str], Optional[str]]:
        """
        함수이름: locate_single_bbox
        기능: 단일 객체(파이카) 바운딩 박스의 중심점이 현재 어느 노드 ROI 또는 섹터 ROI에 위치하는지 판별합니다.
              장애물과 달리 차량 위치는 단일 지점으로 특정해야 하므로 기본적으로 중심점(CENTER)을 사용합니다.
        인자:
            bbox (BBox): 파이카 바운딩 박스 (x1, y1, x2, y2)
            hit_mode (str): 바운딩 박스 중첩 판정 모드 (기본값: "CENTER")
        리턴값:
            Tuple[Optional[str], Optional[str]]: (감지된 노드 ID 또는 None, 감지된 섹터 ID 또는 None)
        """
        x1, y1, x2, y2 = bbox
        cx, cy = (x1 + x2) * 0.5, (y1 + y2) * 0.5

        hit_nodes = [
            roi for roi in self.node_rois.values() if roi.hits_bbox(bbox, hit_mode)
        ]
        if hit_nodes:
            best_node = min(
                hit_nodes,
                key=lambda r: math.hypot(r.center[0] - cx, r.center[1] - cy),
            )
            return best_node.roi_id, None

        hit_sectors = [
            roi for roi in self.sector_rois.values() if roi.hits_bbox(bbox, hit_mode)
        ]
        if hit_sectors:
            best_sector = min(
                hit_sectors,
                key=lambda r: math.hypot(r.center[0] - cx, r.center[1] - cy),
            )
            return None, best_sector.roi_id

        return None, None


class ROIProvider(ABC):
    """
    클래스이름: ROIProvider
    기능: 하드코딩 기반 ROI 생성기(HardcodedROIProvider)와 호모그래피 자동 그리드 생성기(HomographyROIProvider)를
          동일한 규격으로 교체할 수 있도록 정의한 추상 기반 클래스(ABC)입니다.
    주요속성:
        없음 (하위 구현 클래스에서 정의)
    주요메서드:
        build_roi_map: 12개 노드와 17개 섹터가 담긴 ROIMap 인스턴스를 생성하여 반환
    """

    @abstractmethod
    def build_roi_map(self) -> ROIMap:
        """
        함수이름: build_roi_map
        기능: 현재 ROI 설정 방식에 맞춰 12개 노드와 17개 섹터가 포함된 ROIMap 객체를 생성합니다.
        인자:
            없음
        리턴값:
            ROIMap: 생성된 전체 ROI 맵 인스턴스
        """
