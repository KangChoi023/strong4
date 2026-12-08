"""
모듈이름: roi_homography.py
역할: 외곽 4개 모서리 교차로(N1, N4, N12, N9) 픽셀 좌표만으로 카메라 기울기까지 원근 보정하여
      29개(12개 노드 + 17개 섹터) Polygon ROI를 자동 생성하고 JSON으로 입출력하는 확장 ROI 모듈입니다 (ROI_MODE = "HOMOGRAPHY").
주요구성:
    - HomographyROIProvider (클래스): 4점 호모그래피 기반 ROI 자동 생성 및 JSON 직렬화/역직렬화 제공자
    - compute_homography_4pt / apply_homography (함수): 3x3 원근 변환 행렬 계산 및 좌표 투영 함수
    - run_interactive_calibration (함수): 탑뷰 이미지 위 마우스 클릭 4번으로 JSON을 생성하는 CLI 도구
연동모듈:
    - config.py (외곽 모서리 기본값 및 비율 파라미터 참조)
    - roi_base.py (ROIProvider 상속, PolygonROI / ROIMap 생성)
"""

from __future__ import annotations

import argparse
import importlib.util
import json
from pathlib import Path
import sys
from typing import Dict, List, Optional, Sequence, Tuple

if __package__ in (None, ""):
    _pkg_dir = Path(__file__).resolve().parent
    if "control_logic" not in sys.modules:
        _spec = importlib.util.spec_from_file_location(
            "control_logic",
            _pkg_dir / "__init__.py",
            submodule_search_locations=[str(_pkg_dir)],
        )
        if _spec is not None and _spec.loader is not None:
            _mod = importlib.util.module_from_spec(_spec)
            sys.modules["control_logic"] = _mod
            _spec.loader.exec_module(_mod)
    __package__ = "control_logic"

from .config import (
    DEFAULT_OUTER_CORNERS,
    GRID_COLS,
    GRID_ROWS,
    HOMOGRAPHY_CONFIG_PATH,
    NODE_COORDS,
    NODE_ROI_HALF_SIZE_RATIO,
    SECTOR_ROI_HALF_WIDTH_RATIO,
)
from .roi_base import Point2D, PolygonROI, ROIMap, ROIProvider, make_sector_id

# 3x3 원근 변환(Homography) 행렬 타입 별칭
Matrix3x3 = Tuple[
    Tuple[float, float, float],
    Tuple[float, float, float],
    Tuple[float, float, float],
]


def compute_homography_4pt(
    src_pts: Sequence[Point2D], dst_pts: Sequence[Point2D]
) -> Matrix3x3:
    """
    함수이름: compute_homography_4pt
    기능: 4쌍의 2D 대응점(정규화 그리드 좌표 -> 이미지 픽셀 좌표)으로부터 가우스-조르당 소거법으로
          3x3 원근 변환(Homography) 행렬을 계산합니다.
    인자:
        src_pts (Sequence[Point2D]): 변환 전 원본 평면의 4개 (x, y) 좌표 시퀀스
        dst_pts (Sequence[Point2D]): 변환 후 이미지 평면의 4개 (u, v) 픽셀 좌표 시퀀스
    리턴값:
        Matrix3x3: 계산된 3x3 원근 변환 행렬 튜플
    """
    if len(src_pts) != 4 or len(dst_pts) != 4:
        raise ValueError("호모그래피 계산에는 정확히 4쌍의 대응점이 필요합니다.")

    aug: List[List[float]] = []
    for (x, y), (u, v) in zip(src_pts, dst_pts):
        aug.append([x, y, 1.0, 0.0, 0.0, 0.0, -u * x, -u * y, u])
        aug.append([0.0, 0.0, 0.0, x, y, 1.0, -v * x, -v * y, v])

    n = 8
    for col in range(n):
        pivot_row = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[pivot_row][col]) < 1e-12:
            raise ValueError("퇴화(공선점) 좌표로 인해 호모그래피 행렬을 계산할 수 없습니다.")
        aug[col], aug[pivot_row] = aug[pivot_row], aug[col]

        pivot_val = aug[col][col]
        for j in range(col, n + 1):
            aug[col][j] /= pivot_val

        for r in range(n):
            if r != col and abs(aug[r][col]) > 1e-15:
                factor = aug[r][col]
                for j in range(col, n + 1):
                    aug[r][j] -= factor * aug[col][j]

    h = [aug[i][n] for i in range(n)]
    return (
        (h[0], h[1], h[2]),
        (h[3], h[4], h[5]),
        (h[6], h[7], 1.0),
    )


def apply_homography(H: Matrix3x3, pt: Point2D) -> Point2D:
    """
    함수이름: apply_homography
    기능: 3x3 호모그래피 행렬 H를 이용해 정규화 격자 좌표 하나를 이미지 픽셀 좌표로 원근 투영합니다.
    인자:
        H (Matrix3x3): 3x3 원근 변환 행렬
        pt (Point2D): 투영할 격자 평면 (x, y) 좌표
    리턴값:
        Point2D: 투영된 이미지 픽셀 (px, py) 좌표 튜플
    """
    x, y = pt
    w = H[2][0] * x + H[2][1] * y + H[2][2]
    if abs(w) < 1e-12:
        raise ZeroDivisionError("호모그래피 투영 분모가 0에 가깝습니다.")
    px = (H[0][0] * x + H[0][1] * y + H[0][2]) / w
    py = (H[1][0] * x + H[1][1] * y + H[1][2]) / w
    return (round(px, 2), round(py, 2))


class HomographyROIProvider(ROIProvider):
    """
    클래스이름: HomographyROIProvider
    기능: 외곽 4점 모서리 좌표에 대한 원근 변환(또는 저장된 JSON 파일)을 통해 12개 노드와 17개 섹터의
          Polygon ROI를 자동 계산 및 제공하는 확장 ROI 클래스입니다.
    주요속성:
        outer_corners (Dict[str, Point2D]): 외곽 4개 노드("N1", "N4", "N12", "N9") 픽셀 중심 좌표
        json_path (Optional[Path]): 우선 로드할 ROI 설정 JSON 파일 경로
        node_half_size_ratio (float): 격자 간격(1.0) 대비 교차로 ROI 절반 폭 비율
        sector_half_width_ratio (float): 격자 간격(1.0) 대비 섹터 통로 절반 폭 비율
        node_coords (Dict[str, Tuple[int, int]]): 12개 노드의 (row, col) 격자 좌표 사전
        grid_rows / grid_cols (int): 그리드 행·열 크기
    주요메서드:
        build_roi_map: JSON 파일 로드 또는 4점 호모그래피 계산을 통해 ROIMap 반환
        generate_from_corners: 외곽 4점으로부터 29개 다각형 ROI 직접 생성
        save_to_json / load_from_json: ROIMap의 JSON 파일 저장 및 복원
    """

    def __init__(
        self,
        outer_corners: Optional[Dict[str, Point2D]] = None,
        json_path: Optional[Path] = HOMOGRAPHY_CONFIG_PATH,
        node_half_size_ratio: float = NODE_ROI_HALF_SIZE_RATIO,
        sector_half_width_ratio: float = SECTOR_ROI_HALF_WIDTH_RATIO,
        node_coords: Optional[Dict[str, Tuple[int, int]]] = None,
        grid_rows: int = GRID_ROWS,
        grid_cols: int = GRID_COLS,
    ) -> None:
        """
        함수이름: __init__
        기능: 호모그래피 기반 자동 그리드 ROI 생성자를 초기화합니다.
        인자:
            outer_corners (Optional[Dict[str, Point2D]]): 외곽 4개 노드(N1, N4, N12, N9) 픽셀 좌표 사전
            json_path (Optional[Path]): 우선 로드할 저장된 ROI JSON 파일 경로 (None이면 파일 미사용)
            node_half_size_ratio (float): 그리드 간격 대비 교차로 ROI 반경 비율
            sector_half_width_ratio (float): 그리드 간격 대비 섹터 통로 반폭 비율
            node_coords (Optional[Dict[str, Tuple[int, int]]]): 노드별 (row, col) 격자 좌표 사전
            grid_rows (int): 그리드 행 개수 (기본값: 3)
            grid_cols (int): 그리드 열 개수 (기본값: 4)
        리턴값:
            None: 반환값 없음
        """
        self.outer_corners = dict(outer_corners or DEFAULT_OUTER_CORNERS)
        self.json_path = Path(json_path) if json_path else None
        self.node_half_size_ratio = node_half_size_ratio
        self.sector_half_width_ratio = sector_half_width_ratio
        self.node_coords = dict(node_coords or NODE_COORDS)
        self.grid_rows = grid_rows
        self.grid_cols = grid_cols

    def build_roi_map(self) -> ROIMap:
        """
        함수이름: build_roi_map
        기능: 저장된 JSON 설정 파일이 존재하면 이를 로드하고, 없으면 외곽 4점 좌표로부터 전체 ROI 맵을 자동 생성합니다.
        인자:
            없음
        리턴값:
            ROIMap: 생성 또는 복원된 12개 노드 / 17개 섹터 ROI 맵 객체
        """
        if self.json_path and self.json_path.is_file():
            return self.load_from_json(self.json_path)
        return self.generate_from_corners(self.outer_corners)

    def generate_from_corners(self, corners: Dict[str, Point2D]) -> ROIMap:
        """
        함수이름: generate_from_corners
        기능: 외곽 4개 모서리 교차로(N1, N4, N12, N9)의 중심 픽셀 좌표를 원근 변환하여
              29개(12개 노드 + 17개 섹터) 다각형 ROI 전체를 자동 계산합니다.
        인자:
            corners (Dict[str, Point2D]): "N1", "N4", "N12", "N9" 키를 갖는 픽셀 좌표 사전
        리턴값:
            ROIMap: 원근 보정이 적용된 전체 ROI 맵 객체
        """
        required = ("N1", "N4", "N12", "N9")
        for key in required:
            if key not in corners:
                raise KeyError(f"외곽 모서리 좌표 '{key}'가 누락되었습니다.")

        max_col = float(self.grid_cols - 1)
        max_row = float(self.grid_rows - 1)
        src_grid: List[Point2D] = [
            (0.0, 0.0),          # N1 (좌상단)
            (max_col, 0.0),      # N4 (우상단)
            (max_col, max_row),  # N12 (우하단)
            (0.0, max_row),      # N9 (좌하단)
        ]
        dst_pixels: List[Point2D] = [
            corners["N1"],
            corners["N4"],
            corners["N12"],
            corners["N9"],
        ]
        H = compute_homography_4pt(src_grid, dst_pixels)

        r_node = self.node_half_size_ratio
        s_node = r_node * 0.41421356
        w_sec = self.sector_half_width_ratio
        margin = r_node + 0.01

        node_rois: Dict[str, PolygonROI] = {}
        coord_to_node: Dict[Tuple[int, int], str] = {}

        for node_id, (row, col) in self.node_coords.items():
            coord_to_node[(row, col)] = node_id
            gx, gy = float(col), float(row)
            grid_oct = [
                (gx - s_node, gy - r_node),
                (gx + s_node, gy - r_node),
                (gx + r_node, gy - s_node),
                (gx + r_node, gy + s_node),
                (gx + s_node, gy + r_node),
                (gx - s_node, gy + r_node),
                (gx - r_node, gy + s_node),
                (gx - r_node, gy - s_node),
            ]
            px_oct = tuple(apply_homography(H, pt) for pt in grid_oct)
            node_rois[node_id] = PolygonROI(
                roi_id=node_id,
                kind="NODE",
                polygon=px_oct,
                nodes=(node_id,),
            )

        sector_rois: Dict[str, PolygonROI] = {}
        for r in range(self.grid_rows):
            for c in range(self.grid_cols):
                u = coord_to_node[(r, c)]
                if c + 1 < self.grid_cols:
                    v = coord_to_node[(r, c + 1)]
                    sid = make_sector_id(u, v)
                    x1, x2 = float(c) + margin, float(c + 1) - margin
                    y_mid = float(r)
                    grid_quad = [
                        (x1, y_mid - w_sec),
                        (x2, y_mid - w_sec),
                        (x2, y_mid + w_sec),
                        (x1, y_mid + w_sec),
                    ]
                    px_quad = tuple(apply_homography(H, pt) for pt in grid_quad)
                    first, second = sid.split("_")[1], sid.split("_")[2]
                    sector_rois[sid] = PolygonROI(
                        roi_id=sid,
                        kind="SECTOR",
                        polygon=px_quad,
                        nodes=(first, second),
                    )
                if r + 1 < self.grid_rows:
                    v = coord_to_node[(r + 1, c)]
                    sid = make_sector_id(u, v)
                    x_mid = float(c)
                    y1, y2 = float(r) + margin, float(r + 1) - margin
                    grid_quad = [
                        (x_mid - w_sec, y1),
                        (x_mid + w_sec, y1),
                        (x_mid + w_sec, y2),
                        (x_mid - w_sec, y2),
                    ]
                    px_quad = tuple(apply_homography(H, pt) for pt in grid_quad)
                    first, second = sid.split("_")[1], sid.split("_")[2]
                    sector_rois[sid] = PolygonROI(
                        roi_id=sid,
                        kind="SECTOR",
                        polygon=px_quad,
                        nodes=(first, second),
                    )

        return ROIMap(node_rois=node_rois, sector_rois=sector_rois)

    @staticmethod
    def save_to_json(
        roi_map: ROIMap,
        output_path: Path,
        outer_corners: Optional[Dict[str, Point2D]] = None,
    ) -> None:
        """
        함수이름: save_to_json
        기능: 생성된 ROIMap의 노드 및 섹터 다각형 좌표를 JSON 파일로 직렬화하여 저장합니다.
        인자:
            roi_map (ROIMap): 저장할 ROI 맵 객체
            output_path (Path): 저장할 대상 JSON 파일 경로
            outer_corners (Optional[Dict[str, Point2D]]): 함께 기록할 외곽 4점 기준 좌표 사전
        리턴값:
            None: 반환값 없음
        """
        data = {
            "outer_corners": {
                k: [float(v[0]), float(v[1])] for k, v in (outer_corners or {}).items()
            },
            "nodes": {
                nid: {
                    "nodes": list(roi.nodes),
                    "polygon": [[float(x), float(y)] for x, y in roi.polygon],
                }
                for nid, roi in roi_map.node_rois.items()
            },
            "sectors": {
                sid: {
                    "nodes": list(roi.nodes),
                    "polygon": [[float(x), float(y)] for x, y in roi.polygon],
                }
                for sid, roi in roi_map.sector_rois.items()
            },
        }
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(
            json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8"
        )

    @staticmethod
    def load_from_json(input_path: Path) -> ROIMap:
        """
        함수이름: load_from_json
        기능: JSON 파일에 저장된 노드 및 섹터 다각형 정보를 읽어 ROIMap 객체로 복원합니다.
        인자:
            input_path (Path): 읽어올 ROI JSON 파일 경로
        리턴값:
            ROIMap: 복원된 전체 ROI 맵 객체
        """
        raw = json.loads(input_path.read_text(encoding="utf-8"))
        node_rois: Dict[str, PolygonROI] = {}
        for nid, item in raw["nodes"].items():
            node_rois[nid] = PolygonROI(
                roi_id=nid,
                kind="NODE",
                polygon=tuple((float(p[0]), float(p[1])) for p in item["polygon"]),
                nodes=tuple(item["nodes"]),
            )
        sector_rois: Dict[str, PolygonROI] = {}
        for sid, item in raw["sectors"].items():
            sector_rois[sid] = PolygonROI(
                roi_id=sid,
                kind="SECTOR",
                polygon=tuple((float(p[0]), float(p[1])) for p in item["polygon"]),
                nodes=tuple(item["nodes"]),
            )
        return ROIMap(node_rois=node_rois, sector_rois=sector_rois)


def run_interactive_calibration(image_path: Path, output_json: Path) -> None:
    """
    함수이름: run_interactive_calibration
    기능: OpenCV 창에 탑뷰 기준 이미지를 띄우고 마우스로 외곽 4개 모서리(N1 -> N4 -> N12 -> N9)를
          클릭받아 자동 생성된 29개 ROI를 미리보기 및 JSON 파일로 저장합니다.
    인자:
        image_path (Path): 캘리브레이션에 사용할 탑뷰 이미지 파일 경로
        output_json (Path): 생성된 ROI 설정을 저장할 JSON 파일 경로
    리턴값:
        None: 반환값 없음
    """
    import cv2  # type: ignore
    import numpy as np  # type: ignore

    img = cv2.imread(str(image_path))
    if img is None:
        raise FileNotFoundError(f"이미지를 열 수 없습니다: {image_path}")

    order = ["N1", "N4", "N12", "N9"]
    clicked: List[Point2D] = []

    def _on_mouse(event: int, x: int, y: int, _flags: int, _param: object) -> None:
        """
        함수이름: _on_mouse
        기능: OpenCV 마우스 좌클릭 이벤트 발생 시 클릭된 픽셀 좌표를 순서대로 수집합니다.
        인자:
            event (int): OpenCV 마우스 이벤트 코드
            x (int): 클릭된 X 픽셀 좌표
            y (int): 클릭된 Y 픽셀 좌표
            _flags (int): OpenCV 이벤트 플래그 (미사용)
            _param (object): 사용자 전달 파라미터 (미사용)
        리턴값:
            None: 반환값 없음
        """
        if event == cv2.EVENT_LBUTTONDOWN and len(clicked) < 4:
            clicked.append((float(x), float(y)))

    win_name = "ROI Calibration: Click N1 -> N4 -> N12 -> N9 (ESC to cancel, S to save)"
    cv2.namedWindow(win_name)
    cv2.setMouseCallback(win_name, _on_mouse)

    provider = HomographyROIProvider(json_path=None)
    preview_map: Optional[ROIMap] = None

    while True:
        canvas = img.copy()
        for idx, pt in enumerate(clicked):
            cv2.circle(canvas, (int(pt[0]), int(pt[1])), 6, (0, 255, 255), -1)
            cv2.putText(
                canvas,
                order[idx],
                (int(pt[0]) + 8, int(pt[1]) - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 255),
                2,
            )

        if len(clicked) < 4:
            guide = f"Click corner {len(clicked) + 1}/4: {order[len(clicked)]}"
            cv2.putText(canvas, guide, (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
        else:
            corners = {order[i]: clicked[i] for i in range(4)}
            preview_map = provider.generate_from_corners(corners)
            for roi in preview_map.sector_rois.values():
                pts = np.array(roi.polygon, dtype=np.int32).reshape((-1, 1, 2))
                cv2.polylines(canvas, [pts], True, (255, 180, 0), 2)
            for roi in preview_map.node_rois.values():
                pts = np.array(roi.polygon, dtype=np.int32).reshape((-1, 1, 2))
                cv2.polylines(canvas, [pts], True, (0, 255, 0), 2)
            cv2.putText(
                canvas,
                "Press 'S' to save JSON, 'R' to reset, 'ESC' to quit",
                (16, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (50, 255, 50),
                2,
            )

        cv2.imshow(win_name, canvas)
        key = cv2.waitKey(30) & 0xFF
        if key == 27:
            break
        if key in (ord("r"), ord("R")):
            clicked.clear()
            preview_map = None
        if key in (ord("s"), ord("S")) and preview_map is not None:
            corners = {order[i]: clicked[i] for i in range(4)}
            provider.save_to_json(preview_map, output_json, corners)
            print(f"[ROI Calibration] 저장 완료: {output_json}")
            break

    cv2.destroyAllWindows()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="4점 호모그래피 ROI 캘리브레이션 도구")
    parser.add_argument("--image", type=Path, required=True, help="탑뷰 기준 이미지 경로")
    parser.add_argument(
        "--output",
        type=Path,
        default=HOMOGRAPHY_CONFIG_PATH,
        help="저장할 ROI JSON 경로",
    )
    args = parser.parse_args()
    run_interactive_calibration(args.image, args.output)
