"""
모듈이름: roi_hardcoded.py
역할: 실제 라즈베리파이4 천장 카메라 캡처 화면(1024x768)에 부착된 12개 검은 교차로 패드 중심에 맞춰
      노드는 초소형 정팔각형(폭 44px)으로 배치하고, 외곽·내부 구분 없이 17개 모든 섹터를 동일한
      대칭 12각 다각형(양끝 45도 테이퍼) 형태로 균일하게 생성합니다 (ROI_MODE = "HARDCODED").
주요구성:
    - HARDCODED_NODE_CENTERS (상수): 실측 보정된 12개 검은 교차로 패드 중심 (cx, cy) 픽셀 좌표 사전
    - HARDCODED_NODE_POLYGONS / HARDCODED_SECTOR_POLYGONS (상수): 12개 정팔각형 노드 및 17개 대칭 다각형 섹터
    - HardcodedROIProvider (클래스): 입력 해상도 자동 비례 스케일링 및 ROIMap 빌드 담당 클래스
    - build_octagon_polygon / build_mitered_sector_polygons / _scale_polygon (함수): 정팔각형·대칭 섹터 다각형 생성 유틸리티
연동모듈:
    - config.py (NODE_COORDS 참조)
    - roi_base.py (ROIProvider 상속, PolygonROI / ROIMap 생성)
"""

from __future__ import annotations

import math
from typing import Dict, Optional, Tuple

from .roi_base import Point2D, PolygonROI, ROIMap, ROIProvider, make_sector_id

# ============================================================================
# [상수구역] 실제 관제 파이카메라 라이브 캡처(1024x768) 기준 중심점 및 대칭 다각형 치수
# - REFERENCE_RESOLUTION: 기준 카메라 캡처 해상도 (1024x768, 4:3 비율 자동 스케일 지원)
# - OCTAGON_APOTHEM_PX: 교차로 정팔각형 중심~평면 변 거리 (22.0px -> 지름 44px 초소형 정팔각형)
# - CORRIDOR_HALF_WIDTH_PX: 외곽·내부 공통 통로 반폭 (46.0px -> 폭 92px 대칭 다각형, 적치 구역 박스와 충분한 안전 이격)
# - MITER_SEAM_PX: 정팔각형 및 인접 섹터 간 미세 경계 이격(1.5px -> 45도 맞물림 경계 상호 비중첩 보장)
# ============================================================================
REFERENCE_RESOLUTION: Tuple[int, int] = (1024, 768)
OCTAGON_APOTHEM_PX: float = 22.0
CORRIDOR_HALF_WIDTH_PX: float = 46.0
MITER_SEAM_PX: float = 1.5

HARDCODED_NODE_CENTERS: Dict[str, Point2D] = {
    "N1":  (98.0,  104.0), "N2":  (368.0, 102.0), "N3":  (649.0, 103.0), "N4":  (928.0, 108.0),
    "N5":  (88.0,  395.0), "N6":  (366.0, 393.0), "N7":  (651.0, 396.0), "N8":  (927.0, 400.0),
    "N9":  (84.0,  701.0), "N10": (362.0, 701.0), "N11": (651.0, 702.0), "N12": (927.0, 705.0),
}


def build_octagon_polygon(center: Point2D, apothem: float = OCTAGON_APOTHEM_PX) -> Tuple[Point2D, ...]:
    """
    함수이름: build_octagon_polygon
    기능: 교차로 중심 좌표(cx, cy)와 내접 반지름(apothem)으로부터 상하좌우 및 4대각선 면을 갖는
          정팔각형(8개 꼭짓점) 다각형 좌표를 생성합니다.
    인자:
        center (Point2D): 교차로 중심 (cx, cy) 픽셀 좌표
        apothem (float): 중심에서 정팔각형 평면 변까지의 수직 거리 (기본값: 22.0)
    리턴값:
        Tuple[Point2D, ...]: 시계 방향 정팔각형 8개 꼭짓점 좌표 튜플
    """
    cx, cy = center
    r = float(apothem)
    s = round(r * math.tan(math.pi / 8.0), 2)
    return (
        (round(cx - s, 2), round(cy - r, 2)),
        (round(cx + s, 2), round(cy - r, 2)),
        (round(cx + r, 2), round(cy - s, 2)),
        (round(cx + r, 2), round(cy + s, 2)),
        (round(cx + s, 2), round(cy + r, 2)),
        (round(cx - s, 2), round(cy + r, 2)),
        (round(cx - r, 2), round(cy + s, 2)),
        (round(cx - r, 2), round(cy - s, 2)),
    )


def build_mitered_sector_polygons(
    centers: Dict[str, Point2D],
    apothem: float = OCTAGON_APOTHEM_PX,
    half_width: float = CORRIDOR_HALF_WIDTH_PX,
    seam: float = MITER_SEAM_PX,
) -> Dict[Tuple[str, str], Tuple[Point2D, ...]]:
    """
    함수이름: build_mitered_sector_polygons
    기능: 가장자리 섹터와 내부 섹터 구분 없이 17개 모든 섹터를 양끝이 정팔각형 면에 45도로 대칭 수렴하는
          동일한 12각 다각형 형태로 생성합니다. (가장자리가 외곽 테두리까지 길게 이어지지 않고 내부와 동일한 다각형 유지)
    인자:
        centers (Dict[str, Point2D]): 12개 노드의 중심 픽셀 좌표 사전
        apothem (float): 정팔각형 내접 반지름
        half_width (float): 통로 중심선 기준 좌우/상하 대칭 반폭 픽셀
        seam (float): 다각형 상호 비중첩 보장을 위한 미세 이격 픽셀
    리턴값:
        Dict[Tuple[str, str], Tuple[Point2D, ...]]: (노드A, 노드B) 쌍을 키로 하는 17개 대칭 다각형 좌표 사전
    """
    r = float(apothem)
    s = r * math.tan(math.pi / 8.0)
    m = (r + s) * 0.5
    w = float(half_width)
    g = float(seam)

    sectors: Dict[Tuple[str, str], Tuple[Point2D, ...]] = {}

    h_pairs = [
        ("N1", "N2"), ("N2", "N3"), ("N3", "N4"),
        ("N5", "N6"), ("N6", "N7"), ("N7", "N8"),
        ("N9", "N10"), ("N10", "N11"), ("N11", "N12"),
    ]
    v_pairs = [
        ("N1", "N5"), ("N5", "N9"),
        ("N2", "N6"), ("N6", "N10"),
        ("N3", "N7"), ("N7", "N11"),
        ("N4", "N8"), ("N8", "N12"),
    ]

    for u, v in h_pairs:
        ux, uy = centers[u]
        vx, vy = centers[v]
        pts = (
            (ux + r + g, uy - s),
            (ux + m + g, uy - m),
            (ux + w + g, uy - w),
            (vx - w - g, vy - w),
            (vx - m - g, vy - m),
            (vx - r - g, vy - s),
            (vx - r - g, vy + s),
            (vx - m - g, vy + m),
            (vx - w - g, vy + w),
            (ux + w + g, uy + w),
            (ux + m + g, uy + m),
            (ux + r + g, uy + s),
        )
        sectors[(u, v)] = tuple((round(px, 2), round(py, 2)) for px, py in pts)

    for u, v in v_pairs:
        ux, uy = centers[u]
        vx, vy = centers[v]
        pts = (
            (ux - s, uy + r + g),
            (ux + s, uy + r + g),
            (ux + m, uy + m + g),
            (ux + w, uy + w + g),
            (vx + w, vy - w - g),
            (vx + m, vy - m - g),
            (vx + s, vy - r - g),
            (vx - s, vy - r - g),
            (vx - m, vy - m - g),
            (vx - w, vy - w - g),
            (ux - w, uy + w + g),
            (ux - m, uy + m + g),
        )
        sectors[(u, v)] = tuple((round(px, 2), round(py, 2)) for px, py in pts)

    return sectors


HARDCODED_NODE_POLYGONS: Dict[str, Tuple[Point2D, ...]] = {
    nid: build_octagon_polygon(center)
    for nid, center in HARDCODED_NODE_CENTERS.items()
}

HARDCODED_SECTOR_POLYGONS: Dict[Tuple[str, str], Tuple[Point2D, ...]] = (
    build_mitered_sector_polygons(HARDCODED_NODE_CENTERS)
)


def _scale_polygon(
    poly: Tuple[Point2D, ...], scale_x: float, scale_y: float
) -> Tuple[Point2D, ...]:
    """
    함수이름: _scale_polygon
    기능: 기준 해상도(1024x768)로 정의된 다각형 꼭짓점 좌표를 입력 프레임 해상도 비율에 맞게 스케일링합니다.
    인자:
        poly (Tuple[Point2D, ...]): 원본 다각형 꼭짓점 좌표 튜플
        scale_x (float): 가로 방향 배율
        scale_y (float): 세로 방향 배율
    리턴값:
        Tuple[Point2D, ...]: 배율이 적용된 다각형 꼭짓점 좌표 튜플
    """
    if abs(scale_x - 1.0) < 1e-6 and abs(scale_y - 1.0) < 1e-6:
        return poly
    return tuple((round(x * scale_x, 2), round(y * scale_y, 2)) for x, y in poly)


class HardcodedROIProvider(ROIProvider):
    """
    클래스이름: HardcodedROIProvider
    기능: 시연 세트장 탑뷰 스냅샷(1024x768) 기준으로 구축된 12개 초소형 정팔각형 노드 및
          17개 대각선 맞물림 섹터 다각형 좌표를 읽어 ROIMap을 생성하는 기본 ROI 제공 클래스입니다.
    주요속성:
        frame_width (int): 실제 카메라 입력 가로 해상도
        frame_height (int): 실제 카메라 입력 세로 해상도
        auto_scale_resolution (bool): 기준 해상도(1024x768)와 다를 때 비례 스케일링 수행 여부
        _raw_nodes (Dict[str, Tuple[Point2D, ...]]): 원본 정팔각형 노드 다각형 좌표 사전
        _raw_sectors (Dict[Tuple[str, str], Tuple[Point2D, ...]]): 원본 맞물림 섹터 다각형 좌표 사전
    주요메서드:
        build_roi_map: 하드코딩 좌표를 기반으로 ROIMap 객체 생성 및 반환
    """

    def __init__(
        self,
        frame_width: int = REFERENCE_RESOLUTION[0],
        frame_height: int = REFERENCE_RESOLUTION[1],
        node_polygons: Optional[Dict[str, Tuple[Point2D, ...]]] = None,
        sector_polygons: Optional[Dict[Tuple[str, str], Tuple[Point2D, ...]]] = None,
        auto_scale_resolution: bool = True,
    ) -> None:
        """
        함수이름: __init__
        기능: 하드코딩 기반 ROI 제공자를 초기화하고 해상도 스케일링 옵션을 설정합니다.
        인자:
            frame_width (int): 입력 영상 가로 픽셀 해상도 (기본값: 1024)
            frame_height (int): 입력 영상 세로 픽셀 해상도 (기본값: 768)
            node_polygons (Optional[Dict[str, Tuple[Point2D, ...]]]): 커스텀 노드 다각형 사전 (None이면 기본 정팔각형 사용)
            sector_polygons (Optional[Dict[Tuple[str, str], Tuple[Point2D, ...]]]): 커스텀 섹터 다각형 사전 (None이면 기본 맞물림 섹터 사용)
            auto_scale_resolution (bool): 기준 해상도(1024x768) 대비 자동 좌표 스케일링 여부
        리턴값:
            None: 반환값 없음
        """
        self.frame_width = frame_width
        self.frame_height = frame_height
        self._raw_nodes = node_polygons or HARDCODED_NODE_POLYGONS
        self._raw_sectors = sector_polygons or HARDCODED_SECTOR_POLYGONS
        self.auto_scale_resolution = auto_scale_resolution

    def build_roi_map(self) -> ROIMap:
        """
        함수이름: build_roi_map
        기능: 하드코딩된 정팔각형 노드 및 맞물림 섹터 사전을 바탕으로 ROIMap을 생성합니다.
        인자:
            없음
        리턴값:
            ROIMap: 하드코딩 좌표가 반영된 전체 ROI 맵 객체
        """
        scale_x = (
            self.frame_width / REFERENCE_RESOLUTION[0]
            if self.auto_scale_resolution
            else 1.0
        )
        scale_y = (
            self.frame_height / REFERENCE_RESOLUTION[1]
            if self.auto_scale_resolution
            else 1.0
        )

        node_rois: Dict[str, PolygonROI] = {}
        for node_id, poly in self._raw_nodes.items():
            node_rois[node_id] = PolygonROI(
                roi_id=node_id,
                kind="NODE",
                polygon=_scale_polygon(poly, scale_x, scale_y),
                nodes=(node_id,),
            )

        sector_rois: Dict[str, PolygonROI] = {}
        for (u, v), poly in self._raw_sectors.items():
            sid = make_sector_id(u, v)
            first, second = sid.split("_")[1], sid.split("_")[2]
            sector_rois[sid] = PolygonROI(
                roi_id=sid,
                kind="SECTOR",
                polygon=_scale_polygon(poly, scale_x, scale_y),
                nodes=(first, second),
            )

        return ROIMap(node_rois=node_rois, sector_rois=sector_rois)
