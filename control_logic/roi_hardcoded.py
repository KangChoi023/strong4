"""
모듈이름: roi_hardcoded.py
역할: 시연 세트장 탑뷰 스냅샷(1024x768)을 기준으로 12개 교차로는 초소형 정팔각형(폭 44px)으로 최소화하고,
      남은 교차로 공간은 인접한 17개 섹터가 대각선(45도) 및 외곽 분할선으로 빈틈없이 맞물려 점유하는
      Polygon ROI 맵을 생성합니다 (ROI_MODE = "HARDCODED").
주요구성:
    - HARDCODED_NODE_CENTERS (상수): 12개 교차로 중심의 실측 (cx, cy) 픽셀 좌표 사전
    - HARDCODED_NODE_POLYGONS / HARDCODED_SECTOR_POLYGONS (상수): 자동 구축된 12개 정팔각형 및 17개 맞물림 섹터 다각형
    - HardcodedROIProvider (클래스): 입력 해상도 자동 비례 스케일링 및 ROIMap 빌드 담당 클래스
    - build_octagon_polygon / build_mitered_sector_polygons / _scale_polygon (함수): 정팔각형·맞물림 기하 생성 유틸리티
연동모듈:
    - config.py (NODE_COORDS 참조)
    - roi_base.py (ROIProvider 상속, PolygonROI / ROIMap 생성)
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

from .config import NODE_COORDS
from .roi_base import Point2D, PolygonROI, ROIMap, ROIProvider, make_sector_id

# ============================================================================
# [상수구역] 시연 세트장 탑뷰(1024x768) 기준 중심점 및 정팔각형·통로 맞물림 치수
# - REFERENCE_RESOLUTION: 기준 카메라 캡처 해상도 (1024x768, 4:3 비율 자동 스케일 지원)
# - OCTAGON_APOTHEM_PX: 교차로 정팔각형 중심~평면 변 거리 (22.0px -> 지름 44px 초소형 정팔각형)
# - CORRIDOR_HALF_WIDTH_IN_PX: 적치 구역 방향 내부 통로 반폭 (54.0px -> 6개 적치 박스와 45~58px 안전 이격)
# - CORRIDOR_HALF_WIDTH_OUT_PX: 세트장 외곽 테두리 방향 확장 반폭 (66.0px -> 외곽 밀착 주행 차량 포착)
# - MITER_SEAM_PX: 정팔각형과 인접 섹터 간 미세 경계 이격(1.5px -> 다각형 상호 비중첩 보장)
# ============================================================================
REFERENCE_RESOLUTION: Tuple[int, int] = (1024, 768)
OCTAGON_APOTHEM_PX: float = 22.0
CORRIDOR_HALF_WIDTH_IN_PX: float = 54.0
CORRIDOR_HALF_WIDTH_OUT_PX: float = 66.0
MITER_SEAM_PX: float = 1.5

HARDCODED_NODE_CENTERS: Dict[str, Point2D] = {
    "N1":  (78.0,  76.0),  "N2":  (380.0,  78.0),  "N3":  (659.0,  81.0),  "N4":  (948.0,  83.0),
    "N5":  (75.0, 382.0),  "N6":  (376.0, 385.0),  "N7":  (660.0, 389.0),  "N8":  (950.0, 391.0),
    "N9":  (72.0, 686.0),  "N10": (372.0, 686.0),  "N11": (660.0, 688.0),  "N12": (952.0, 690.0),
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
    w_in: float = CORRIDOR_HALF_WIDTH_IN_PX,
    w_out: float = CORRIDOR_HALF_WIDTH_OUT_PX,
    seam: float = MITER_SEAM_PX,
) -> Dict[Tuple[str, str], Tuple[Point2D, ...]]:
    """
    함수이름: build_mitered_sector_polygons
    기능: 초소형 정팔각형 노드 바깥의 교차로 빈 공간을 맞닿은 섹터들이 45도 대각선(내부 코너)과
          외곽 이등분선(T자/L자 경계)으로 골고루 빈틈없이 분할 점유하는 17개 섹터 다각형을 계산합니다.
    인자:
        centers (Dict[str, Point2D]): 12개 노드의 중심 픽셀 좌표 사전
        apothem (float): 정팔각형 내접 반지름
        w_in (float): 적치 구역 방향 통로 반폭
        w_out (float): 외곽 테두리 방향 통로 반폭
        seam (float): 다각형 상호 비중첩 보장을 위한 미세 이격 픽셀
    리턴값:
        Dict[Tuple[str, str], Tuple[Point2D, ...]]: (노드A, 노드B) 쌍을 키로 하는 17개 다각형 좌표 사전
    """
    r = float(apothem)
    s = r * math.tan(math.pi / 8.0)
    m = (r + s) * 0.5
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
        ru, cu_idx = NODE_COORDS[u]
        _, cv_idx = NODE_COORDS[v]

        top_u = uy - w_out if ru == 0 else uy - w_in
        top_v = vy - w_out if ru == 0 else vy - w_in
        bot_u = uy + w_out if ru == 2 else uy + w_in
        bot_v = vy + w_out if ru == 2 else vy + w_in

        pts: List[Point2D] = []
        # 좌상단 (u 동쪽/상단 맞물림)
        if ru == 0:
            if cu_idx == 0:
                pts.extend([(ux - m, uy - m - g), (ux - w_out, top_u)])
            else:
                pts.extend([(ux + g, uy - r - g), (ux + g, top_u)])
        else:
            pts.extend([(ux + m + g, uy - m), (ux + w_in, top_u)])

        # 우상단 (v 서쪽/상단 맞물림)
        if ru == 0:
            if cv_idx == 3:
                pts.extend([
                    (vx + w_out, top_v),
                    (vx + m, vy - m - g),
                    (vx + s, vy - r - g),
                    (vx - s, vy - r - g),
                    (vx - r - g, vy - s),
                ])
            else:
                pts.extend([
                    (vx - g, top_v),
                    (vx - g, vy - r - g),
                    (vx - s, vy - r - g),
                    (vx - r - g, vy - s),
                ])
        else:
            pts.extend([(vx - w_in, top_v), (vx - m - g, vy - m), (vx - r - g, vy - s)])

        # 우하단 (v 서쪽/하단 맞물림)
        if ru == 2:
            if cv_idx == 3:
                pts.extend([
                    (vx - r - g, vy + s),
                    (vx - s, vy + r + g),
                    (vx + s, vy + r + g),
                    (vx + m, vy + m + g),
                    (vx + w_out, bot_v),
                ])
            else:
                pts.extend([
                    (vx - r - g, vy + s),
                    (vx - s, vy + r + g),
                    (vx - g, vy + r + g),
                    (vx - g, bot_v),
                ])
        else:
            pts.extend([(vx - r - g, vy + s), (vx - m - g, vy + m), (vx - w_in, bot_v)])

        # 좌하단 (u 동쪽/하단 맞물림) 및 u 정팔각형 동쪽 면 복귀
        if ru == 2:
            if cu_idx == 0:
                pts.extend([
                    (ux - w_out, bot_u),
                    (ux - m, uy + m + g),
                    (ux - s, uy + r + g),
                    (ux + s, uy + r + g),
                    (ux + r + g, uy + s),
                ])
            else:
                pts.extend([
                    (ux + g, bot_u),
                    (ux + g, uy + r + g),
                    (ux + s, uy + r + g),
                    (ux + r + g, uy + s),
                ])
        else:
            pts.extend([(ux + w_in, bot_u), (ux + m + g, uy + m), (ux + r + g, uy + s)])

        pts.append((ux + r + g, uy - s))
        if ru == 0 and cu_idx == 0:
            pts.extend([(ux + s, uy - r - g), (ux - s, uy - r - g)])
        elif ru == 0 and cu_idx > 0:
            pts.append((ux + s, uy - r - g))

        sectors[(u, v)] = tuple((round(px, 2), round(py, 2)) for px, py in pts)

    for u, v in v_pairs:
        ux, uy = centers[u]
        vx, vy = centers[v]
        ru, c_idx = NODE_COORDS[u]
        rv, _ = NODE_COORDS[v]

        left_u = ux - w_out if c_idx == 0 else ux - w_in
        left_v = vx - w_out if c_idx == 0 else vx - w_in
        right_u = ux + w_out if c_idx == 3 else ux + w_in
        right_v = vx + w_out if c_idx == 3 else vx + w_in

        pts = []
        # 상단 우측 (u 남쪽/우측 맞물림)
        if c_idx == 3:
            if ru == 0:
                pts.extend([
                    (ux + s, uy + r + g),
                    (ux + r + g, uy + s),
                    (ux + r + g, uy - s),
                    (ux + m + g, uy - m),
                    (right_u, uy - w_out),
                ])
            else:
                pts.extend([
                    (ux + s, uy + r + g),
                    (ux + r + g, uy + s),
                    (ux + r + g, uy + g),
                    (right_u, uy + g),
                ])
        else:
            pts.extend([(ux + s, uy + r + g), (ux + m, uy + m + g), (right_u, uy + w_in)])

        # 하단 우측 (v 북쪽/우측 맞물림)
        if c_idx == 3:
            if rv == 2:
                pts.extend([
                    (right_v, vy + w_out),
                    (vx + m + g, vy + m),
                    (vx + r + g, vy + s),
                    (vx + r + g, vy - s),
                    (vx + s, vy - r - g),
                ])
            else:
                pts.extend([
                    (right_v, vy - g),
                    (vx + r + g, vy - g),
                    (vx + r + g, vy - s),
                    (vx + s, vy - r - g),
                ])
        else:
            pts.extend([(right_v, vy - w_in), (vx + m, vy - m - g), (vx + s, vy - r - g)])

        # 하단 좌측 (v 북쪽/좌측 맞물림)
        if c_idx == 0:
            if rv == 2:
                pts.extend([
                    (vx - s, vy - r - g),
                    (vx - r - g, vy - s),
                    (vx - r - g, vy + s),
                    (vx - m - g, vy + m),
                    (left_v, vy + w_out),
                ])
            else:
                pts.extend([
                    (vx - s, vy - r - g),
                    (vx - r - g, vy - s),
                    (vx - r - g, vy - g),
                    (left_v, vy - g),
                ])
        else:
            pts.extend([(vx - s, vy - r - g), (vx - m, vy - m - g), (left_v, vy - w_in)])

        # 상단 좌측 (u 남쪽/좌측 맞물림)
        if c_idx == 0:
            if ru == 0:
                pts.extend([
                    (left_u, uy - w_out),
                    (ux - m - g, uy - m),
                    (ux - r - g, uy - s),
                    (ux - r - g, uy + s),
                    (ux - s, uy + r + g),
                ])
            else:
                pts.extend([
                    (left_u, uy + g),
                    (ux - r - g, uy + g),
                    (ux - r - g, uy + s),
                    (ux - s, uy + r + g),
                ])
        else:
            pts.extend([(left_u, uy + w_in), (ux - m, uy + m + g), (ux - s, uy + r + g)])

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
