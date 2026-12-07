"""
모듈이름: map_graph.py
역할: 3x4 그리드 그래프 위상 관리, ROI 장애물 연속 프레임 디바운싱, 기진입 섹터 예외 처리,
      관제 비전 기반 파이카 위치·방향(Heading) 주 추적 및 MQTT 통과 노드 크로스체크를 담당합니다.
주요구성:
    - DebounceState (데이터클래스): 단일 노드/섹터의 연속 감지·미감지 디바운싱 상태기
    - AGVPose (데이터클래스): 파이카의 현재 노드, 전방 노드, 진입 섹터, 차체 정면 방향 스냅샷
    - CrossCheckResult (데이터클래스): 비전 위치와 MQTT passed_node 대조 결과 구조체
    - MapGraph (클래스): 그래프 인접 관계, 장애물 차단 상태, 차량 위치 추적을 통합 관리하는 핵심 클래스
    - cardinal_direction / create_roi_provider (함수): 방위 계산 및 ROI 제공자 팩토리 함수
연동모듈:
    - roi_base.py, roi_hardcoded.py, roi_homography.py (ROI 생성 및 바운딩 박스 매칭)
    - path_planner.py, state_machine.py, visualizer.py (그래프 차단 및 차량 위치 조회)
"""

from __future__ import annotations

from dataclasses import dataclass
import logging
import threading
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

from .config import ControlConfig
from .roi_base import BBox, ROIMap, ROIProvider, make_sector_id
from .roi_hardcoded import HardcodedROIProvider
from .roi_homography import HomographyROIProvider

logger = logging.getLogger(__name__)

# ============================================================================
# [상수구역] 4방위 코드 및 180도 정반대 방위 매핑
# - HEADINGS: 북("N"), 남("S"), 동("E"), 서("W") 4방위 튜플
# - OPPOSITE_HEADING: 직선 후진 및 180도 역방향 판정에 사용하는 반대 방위 사전
# ============================================================================
HEADINGS = ("N", "S", "E", "W")
OPPOSITE_HEADING: Dict[str, str] = {"N": "S", "S": "N", "E": "W", "W": "E"}


def cardinal_direction(
    coords: Dict[str, Tuple[int, int]], from_node: str, to_node: str
) -> str:
    """
    함수이름: cardinal_direction
    기능: 인접한 두 노드의 격자 (row, col) 좌표 차이로부터 방위 방향(N/S/E/W)을 계산합니다.
    인자:
        coords (Dict[str, Tuple[int, int]]): 노드 ID별 (row, col) 좌표 사전
        from_node (str): 출발 기준 노드 ID
        to_node (str): 도착 대상 인접 노드 ID
    리턴값:
        str: 이동 방위 문자열 ("N" | "S" | "E" | "W")
    """
    r1, c1 = coords[from_node]
    r2, c2 = coords[to_node]
    dr, dc = r2 - r1, c2 - c1
    if abs(dr) + abs(dc) != 1:
        raise ValueError(f"인접하지 않은 노드 쌍입니다: {from_node} -> {to_node}")
    if dr == -1:
        return "N"
    if dr == 1:
        return "S"
    if dc == 1:
        return "E"
    return "W"


@dataclass
class DebounceState:
    """
    클래스이름: DebounceState
    기능: 단일 노드 또는 섹터 ROI에서 프레임 간 오탐지/미탐지 채터링(Chattering)을 방지하기 위해
          연속 감지/미감지 횟수를 누적하여 BLOCKED/OPEN 전환 여부를 결정하는 데이터클래스입니다.
    주요속성:
        on_threshold (int): BLOCKED 전환에 필요한 연속 감지 프레임 임계값
        off_threshold (int): OPEN 해제에 필요한 연속 미감지 프레임 임계값
        blocked (bool): 현재 차단 상태 여부 (True: BLOCKED, False: OPEN)
        on_count (int): 현재 누적된 연속 감지 프레임 수
        off_count (int): 현재 누적된 연속 미감지 프레임 수
    주요메서드:
        update: 현재 프레임 감지 여부 반영 및 상태 전환 발생 여부 반환
    """

    on_threshold: int
    off_threshold: int
    blocked: bool = False
    on_count: int = 0
    off_count: int = 0

    def update(self, occupied_now: bool) -> bool:
        """
        함수이름: update
        기능: 단일 프레임의 장애물 점유 여부를 입력받아 연속 감지/미감지 카운터를 갱신하고,
              임계값 도달 시 차단(BLOCKED) 또는 해제(OPEN) 상태로 전환합니다.
        인자:
            occupied_now (bool): 현재 프레임에서 해당 ROI에 장애물이 감지되었는지 여부
        리턴값:
            bool: 이번 호출로 인해 차단 상태(blocked)가 변경되었으면 True, 유지되었으면 False
        """
        if not self.blocked:
            if occupied_now:
                self.on_count += 1
                if self.on_count >= self.on_threshold:
                    self.blocked = True
                    self.on_count = 0
                    self.off_count = 0
                    return True
            else:
                self.on_count = 0
        else:
            if not occupied_now:
                self.off_count += 1
                if self.off_count >= self.off_threshold:
                    self.blocked = False
                    self.off_count = 0
                    self.on_count = 0
                    return True
            else:
                self.off_count = 0
        return False


@dataclass(frozen=True)
class AGVPose:
    """
    클래스이름: AGVPose
    기능: 관제 시스템이 파악하고 있는 파이카의 현재 물리적 위치, 진입 섹터, 차체 정면 방향 및
          통과 노드 이력을 담는 불변 스냅샷 데이터클래스입니다.
    주요속성:
        curr_node (str): 가장 최근 통과했거나 현재 머물고 있는 교차로 노드 ID
        next_node (Optional[str]): 섹터 주행 중일 때 차체 정면이 향하는 전방 교차로 ID (교차로 위면 None)
        active_sector (Optional[str]): 현재 진입해 있는 섹터 ID (기진입 섹터 예외 처리 대상, 교차로 위면 None)
        heading (str): 현재 차체 정면 방위 ("N" | "S" | "E" | "W")
        at_node (bool): 차량이 교차로 ROI 위에 위치해 있는지 여부
        is_reversing (bool): 현재 직선 후진(B) 이동 중인지 여부
        node_history (Tuple[str, ...]): 출발지부터 순서대로 통과한 교차로 이력 튜플
    """

    curr_node: str
    next_node: Optional[str]
    active_sector: Optional[str]
    heading: str
    at_node: bool
    is_reversing: bool
    node_history: Tuple[str, ...]


@dataclass(frozen=True)
class CrossCheckResult:
    """
    클래스이름: CrossCheckResult
    기능: 관제 자체 비전이 추적한 차량 노드와 파이카가 MQTT로 보고한 passed_node 간의
          일치 여부 및 폴백 적용 결과를 담는 불변 데이터클래스입니다.
    주요속성:
        matched (bool): 비전 추적 노드와 MQTT 보고 노드가 일치하는지 여부
        vision_node (str): 대조 시점의 관제 비전 기준 현재 노드 ID
        mqtt_node (str): 파이카가 MQTT로 보고한 통과 노드 ID
        fallback_applied (bool): 비전 연속 미탐지로 인해 MQTT 노드로 폴백 위치 보정이 수행되었는지 여부
        message (str): QA 로그 기록용 상세 판정 메시지
    """

    matched: bool
    vision_node: str
    mqtt_node: str
    fallback_applied: bool
    message: str


def create_roi_provider(config: ControlConfig) -> ROIProvider:
    """
    함수이름: create_roi_provider
    기능: ControlConfig의 roi_mode("HARDCODED" 또는 "HOMOGRAPHY")에 맞는 ROIProvider 객체를 생성합니다.
    인자:
        config (ControlConfig): 관제 설정 데이터 객체
    리턴값:
        ROIProvider: 선택된 방식의 ROI 제공자 인스턴스
    """
    mode = config.roi_mode.upper()
    if mode == "HARDCODED":
        return HardcodedROIProvider(
            frame_width=config.frame_width,
            frame_height=config.frame_height,
        )
    if mode == "HOMOGRAPHY":
        return HomographyROIProvider(
            outer_corners=config.default_outer_corners,
            json_path=config.homography_config_path,
            node_half_size_ratio=config.node_roi_half_size_ratio,
            sector_half_width_ratio=config.sector_roi_half_width_ratio,
            node_coords=config.node_coords,
            grid_rows=config.grid_rows,
            grid_cols=config.grid_cols,
        )
    raise ValueError(f"알 수 없는 ROI_MODE: {config.roi_mode}")


class MapGraph:
    """
    클래스이름: MapGraph
    기능: 3x4 그리드 그래프의 노드(12개)·섹터(17개) 연결 구조와 장애물 디바운싱 상태를 스레드 안전하게 관리하고,
          비전 추론 결과 기반 파이카 위치·방향 추적 및 MQTT 크로스체크를 수행하는 핵심 맵 클래스입니다.
    주요속성:
        config (ControlConfig): 관제 하이퍼파라미터 설정 객체
        roi_map (ROIMap): 현재 ROI_MODE로 생성된 29개 다각형 ROI 맵
        adjacency (Dict[str, List[str]]): 각 노드별 인접 노드 리스트 (동->남->서->북 순)
        all_sectors (Set[str]): 전체 17개 섹터 ID 집합
        _node_states / _sector_states (Dict[str, DebounceState]): 노드 및 섹터별 디바운싱 상태 사전
        _curr_node / _next_node / _active_sector / _heading: 차량 위치 및 차체 정면 방향 추적 상태
    주요메서드:
        update_vision: 장애물 및 파이카 바운딩 박스 통합 반영
        update_obstacles / update_agv_vision: 장애물 디바운싱 및 차량 위치 개별 갱신
        crosscheck_mqtt_node: 파이카 MQTT passed_node 보고와의 위치 대조 및 폴백 처리
        is_edge_traversable: 노드/섹터 차단 및 기진입 섹터 예외를 반영한 통행 가능 여부 판정
        get_pose: 현재 파이카 위치·방향 스냅샷(AGVPose) 반환
    """

    def __init__(
        self,
        config: Optional[ControlConfig] = None,
        roi_provider: Optional[ROIProvider] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: 3x4 격자 그래프 인접 리스트, 29개 ROI 맵, 디바운싱 상태기 및 초기 차량 위치를 초기화합니다.
        인자:
            config (Optional[ControlConfig]): 관제 설정 객체 (None이면 기본 설정 생성)
            roi_provider (Optional[ROIProvider]): 외부 주입용 ROI 제공자 (None이면 config.roi_mode에 따라 자동 생성)
        리턴값:
            None: 반환값 없음
        """
        self.config = config or ControlConfig()
        self.config.validate()
        self._lock = threading.RLock()

        provider = roi_provider or create_roi_provider(self.config)
        self.roi_map: ROIMap = provider.build_roi_map()

        self.adjacency: Dict[str, List[str]] = {n: [] for n in self.config.node_coords}
        coord_to_node = {rc: nid for nid, rc in self.config.node_coords.items()}
        self.all_sectors: Set[str] = set()

        direction_deltas = [(0, 1), (1, 0), (0, -1), (-1, 0)]  # E, S, W, N
        for nid, (r, c) in self.config.node_coords.items():
            for dr, dc in direction_deltas:
                nbr = coord_to_node.get((r + dr, c + dc))
                if nbr is not None:
                    self.adjacency[nid].append(nbr)
                    self.all_sectors.add(make_sector_id(nid, nbr))

        self._node_states: Dict[str, DebounceState] = {
            nid: DebounceState(
                self.config.obstacle_on_frames, self.config.obstacle_off_frames
            )
            for nid in self.config.node_coords
        }
        self._sector_states: Dict[str, DebounceState] = {
            sid: DebounceState(
                self.config.obstacle_on_frames, self.config.obstacle_off_frames
            )
            for sid in self.all_sectors
        }

        self._curr_node: str = self.config.start_node
        self._next_node: Optional[str] = None
        self._active_sector: Optional[str] = None
        self._heading: str = self.config.init_heading
        self._at_node: bool = True
        self._is_reversing: bool = False
        self._node_history: List[str] = [self.config.start_node]

        self._candidate_loc: Tuple[Optional[str], Optional[str]] = (None, None)
        self._candidate_loc_count: int = 0
        self._vision_loss_frames: int = 0
        self._has_active_vision_agv: bool = False

        # 파이카 미학습(MQTT 단독) 모드에서도 기진입 섹터와 방향을 결정론적으로 추론하기 위한 계획 캐시
        self._planned_nodes: List[str] = []
        self._planned_commands: List[str] = []
        self._last_mqtt_node: Optional[str] = None
        self._last_mqtt_seq: Optional[int] = None
        self._saw_moving_since_reverse: bool = False

    def update_vision(
        self,
        obstacle_bboxes: Sequence[BBox],
        agv_bboxes: Optional[Sequence[BBox]] = None,
    ) -> bool:
        """
        함수이름: update_vision
        기능: 비전 추론 모델의 파이카 박스와 장애물 박스를 분리 반영하여 차량 위치 추적과
              장애물 디바운싱 갱신을 한 번에 수행합니다.
        인자:
            obstacle_bboxes (Sequence[BBox]): 장애물 클래스 바운딩 박스 시퀀스
            agv_bboxes (Optional[Sequence[BBox]]): 파이카(AGV) 클래스 바운딩 박스 시퀀스 (미전달 시 None)
        리턴값:
            bool: 장애물 디바운싱 결과 노드 또는 섹터 차단 상태가 하나라도 변경되었으면 True, 아니면 False
        """
        with self._lock:
            if agv_bboxes is not None:
                self.update_agv_vision(agv_bboxes)
            return self.update_obstacles(obstacle_bboxes)

    def update_obstacles(self, bboxes: Iterable[BBox]) -> bool:
        """
        함수이름: update_obstacles
        기능: 장애물 바운딩 박스 목록과 29개 ROI의 중첩 여부를 판정하여 연속 프레임 디바운싱을 갱신합니다.
        인자:
            bboxes (Iterable[BBox]): 장애물 바운딩 박스 (x1, y1, x2, y2) 이터러블
        리턴값:
            bool: 맵 내 노드 또는 섹터의 BLOCKED/OPEN 상태가 변경되었으면 True, 아니면 False
        """
        with self._lock:
            bbox_list = list(bboxes)
            hit_nodes = set(
                self.roi_map.find_matching_nodes(bbox_list, self.config.bbox_hit_mode)
            )
            hit_sectors = set(
                self.roi_map.find_matching_sectors(bbox_list, self.config.bbox_hit_mode)
            )

            changed = False
            for nid, st in self._node_states.items():
                if st.update(nid in hit_nodes):
                    changed = True
                    logger.info(
                        "[MAP] Node %s -> %s", nid, "BLOCKED" if st.blocked else "OPEN"
                    )

            for sid, st in self._sector_states.items():
                if st.update(sid in hit_sectors):
                    changed = True
                    logger.info(
                        "[MAP] Sector %s -> %s",
                        sid,
                        "BLOCKED" if st.blocked else "OPEN",
                    )

            return changed

    def update_agv_vision(self, agv_bboxes: Sequence[BBox]) -> Optional[AGVPose]:
        """
        함수이름: update_agv_vision
        기능: 관제 비전 모델이 인식한 파이카 바운딩 박스로부터 현재 위치한 교차로 또는 진입 섹터를
              주(Primary) 기준으로 갱신합니다.
        인자:
            agv_bboxes (Sequence[BBox]): 탐지된 파이카 바운딩 박스 (x1, y1, x2, y2) 시퀀스
        리턴값:
            Optional[AGVPose]: 파이카가 유효 ROI 내부에서 탐지되면 최신 AGVPose 스냅샷, 미탐지 시 None
        """
        with self._lock:
            if not agv_bboxes:
                self._vision_loss_frames += 1
                self._candidate_loc_count = 0
                if self._vision_loss_frames >= self.config.agv_vision_loss_frames:
                    self._has_active_vision_agv = False
                return None

            primary_bbox = max(
                agv_bboxes,
                key=lambda b: abs((b[2] - b[0]) * (b[3] - b[1])),
            )
            # 차량 위치는 다중 모서리가 아닌 중심점(CENTER)으로 단일 지점 특정
            node_id, sector_id = self.roi_map.locate_single_bbox(
                primary_bbox, hit_mode="CENTER"
            )
            if node_id is None and sector_id is None:
                self._vision_loss_frames += 1
                self._candidate_loc_count = 0
                if self._vision_loss_frames >= self.config.agv_vision_loss_frames:
                    self._has_active_vision_agv = False
                return None

            self._vision_loss_frames = 0
            self._has_active_vision_agv = True
            detected_loc = (node_id, sector_id)
            if detected_loc == self._candidate_loc:
                self._candidate_loc_count += 1
            else:
                self._candidate_loc = detected_loc
                self._candidate_loc_count = 1

            # 현재 위치(노드/진입 섹터)와 물리적으로 직접 맞닿은 인접 전이는 저FPS 통과 누락 방지를 위해
            # 즉시(1프레임) 반영하고, 비인접 원거리 점프는 노이즈 필터링을 위해 agv_loc_on_frames를 요구함
            required_frames = (
                1
                if self._is_adjacent_location(node_id, sector_id)
                else self.config.agv_loc_on_frames
            )
            if self._candidate_loc_count < required_frames:
                return self.get_pose()

            if node_id is not None:
                self._apply_node_arrival(node_id, source="VISION")
            elif sector_id is not None:
                self._apply_sector_entry(sector_id, source="VISION")

            return self.get_pose()

    def _is_adjacent_location(
        self, node_id: Optional[str], sector_id: Optional[str]
    ) -> bool:
        """
        함수이름: _is_adjacent_location
        기능: 비전에서 새로 감지된(node_id, sector_id)가 현재 차량의 노드 또는 진입 섹터와
              물리적으로 맞닿아 있는 정상 연속 주행 경로인지 판별합니다.
        인자:
            node_id (Optional[str]): 감지된 교차로 노드 ID
            sector_id (Optional[str]): 감지된 통로 섹터 ID
        리턴값:
            bool: 현재 위치와 동일하거나 직접 연결된 인접 구간이면 True, 원거리 점프이면 False
        """
        if node_id is not None:
            if node_id == self._curr_node or node_id == self._next_node:
                return True
            if self._active_sector is not None:
                sec_nodes = self.roi_map.sector_rois[self._active_sector].nodes
                return node_id in sec_nodes
            return node_id in self.adjacency.get(self._curr_node, [])

        if sector_id is not None:
            if sector_id == self._active_sector:
                return True
            sec_nodes = self.roi_map.sector_rois[sector_id].nodes
            return self._curr_node in sec_nodes or (
                self._next_node is not None and self._next_node in sec_nodes
            )

        return False

    def notify_command_dispatched(
        self,
        start_cmd: str,
        planned_nodes: Sequence[str],
        planned_commands: Sequence[str] = (),
    ) -> None:
        """
        함수이름: notify_command_dispatched
        기능: 관제 FSM에서 새 경로 명령이 송신될 때 초기 구동 방향과 계획 시퀀스를 저장하고,
              파이카 미학습(비전 좌표 없음) 모드에서는 출발 즉시 첫 진입 섹터(기진입 섹터)를 추론 설정합니다.
        인자:
            start_cmd (str): 수신 즉시 실행될 초기 명령 ("S" | "L" | "R" | "B" | "P")
            planned_nodes (Sequence[str]): 전송된 목표 방문 노드 시퀀스
            planned_commands (Sequence[str]): 각 방문 노드에서 수행할 명령 시퀀스
        리턴값:
            None: 반환값 없음
        """
        with self._lock:
            if start_cmd in ("S", "L", "R", "B") and planned_nodes:
                self._planned_nodes = list(planned_nodes)
                self._planned_commands = list(planned_commands)
            elif start_cmd == "P":
                self._planned_nodes = []
                self._planned_commands = []

            if start_cmd == "B":
                self._is_reversing = True
                self._saw_moving_since_reverse = False
                if (
                    not self._has_active_vision_agv
                    and self._at_node
                    and planned_nodes
                    and planned_nodes[0] in self.adjacency[self._curr_node]
                ):
                    # 교차로 위에서 후방 인접 노드로 180도 직선 후진 출발하는 경우 기진입 섹터 추론
                    rear_target = planned_nodes[0]
                    front_node = self._curr_node
                    self._curr_node = rear_target
                    self._next_node = front_node
                    self._active_sector = make_sector_id(rear_target, front_node)
                    self._at_node = False
            elif start_cmd in ("S", "L", "R"):
                self._is_reversing = False
                if self._at_node and planned_nodes:
                    first_target = planned_nodes[0]
                    if first_target in self.adjacency[self._curr_node]:
                        self._heading = cardinal_direction(
                            self.config.node_coords, self._curr_node, first_target
                        )
                        if not self._has_active_vision_agv:
                            # 비전 파이카 박스가 없는 모드에서는 출발과 동시에 첫 섹터 진입 상태로 추론
                            self._next_node = first_target
                            self._active_sector = make_sector_id(
                                self._curr_node, first_target
                            )
                            self._at_node = False

    _TRACKING_FIELDS = (
        "_curr_node", "_next_node", "_active_sector", "_heading", "_at_node", "_is_reversing",
        "_node_history", "_candidate_loc", "_candidate_loc_count", "_vision_loss_frames",
        "_has_active_vision_agv", "_planned_nodes", "_planned_commands", "_last_mqtt_node",
        "_last_mqtt_seq", "_saw_moving_since_reverse",
    )

    def export_tracking_state(self) -> Dict[str, object]:
        """
        함수이름: export_tracking_state
        기능: 파이카 위치 추적 상태(현재 노드·섹터·방향·후진 여부·계획 시퀀스·MQTT 이벤트 기준)를 복사해 반환합니다.
              장애물 디바운싱 상태는 포함하지 않습니다. v0.7 계획이 거부·유실되었을 때 송신 직전 상태로
              되돌리기 위해 FSM이 계획 송신 직전에 호출합니다.
        인자:
            없음
        리턴값:
            Dict[str, object]: 필드명 -> 값(리스트는 복사본) 사전
        """
        with self._lock:
            state: Dict[str, object] = {}
            for name in self._TRACKING_FIELDS:
                value = getattr(self, name)
                state[name] = list(value) if isinstance(value, list) else value
            return state

    def import_tracking_state(self, state: Dict[str, object]) -> None:
        """
        함수이름: import_tracking_state
        기능: export_tracking_state()로 저장한 위치 추적 상태를 되돌립니다 (장애물 상태는 그대로 유지).
        인자:
            state (Dict[str, object]): export_tracking_state() 결과
        리턴값:
            None: 반환값 없음
        """
        with self._lock:
            for name in self._TRACKING_FIELDS:
                value = state[name]
                setattr(self, name, list(value) if isinstance(value, list) else value)

    def _record_history(self, node_id: str, is_reversing: bool) -> None:
        """
        함수이름: _record_history
        기능: 차량의 전진 통과 또는 후진 복귀 여부에 맞춰 통과 노드 이력 스택(node_history)을 갱신합니다.
        인자:
            node_id (str): 방금 도착하거나 복귀한 노드 ID
            is_reversing (bool): 직선 후진 복귀 중인지 여부
        리턴값:
            None: 반환값 없음
        """
        if is_reversing:
            if node_id in self._node_history:
                while len(self._node_history) > 1 and self._node_history[-1] != node_id:
                    self._node_history.pop()
            elif not self._node_history or self._node_history[-1] != node_id:
                self._node_history.append(node_id)
        else:
            if not self._node_history or self._node_history[-1] != node_id:
                self._node_history.append(node_id)

    def _apply_node_arrival(self, node_id: str, source: str = "VISION") -> None:
        """
        함수이름: _apply_node_arrival
        기능: 차량이 특정 교차로(노드 ROI)에 진입했을 때 현재 노드, 차체 방향(후진 시 유지),
              통과 이력을 내부 상태에 반영합니다.
        인자:
            node_id (str): 진입이 확인된 교차로 노드 ID
            source (str): 위치 갱신 출처 태그 문자열 (기본값: "VISION")
        리턴값:
            None: 반환값 없음
        """
        prev_node = self._curr_node
        was_at_node = self._at_node

        if node_id != prev_node:
            if not self._is_reversing and node_id in self.adjacency[prev_node]:
                self._heading = cardinal_direction(
                    self.config.node_coords, prev_node, node_id
                )
            self._curr_node = node_id
            self._record_history(node_id, self._is_reversing)
            logger.info(
                "[POSE:%s] Node arrived: %s -> %s (heading=%s, reversing=%s)",
                source,
                prev_node,
                node_id,
                self._heading,
                self._is_reversing,
            )
        elif not was_at_node:
            logger.info(
                "[POSE:%s] Returned to node: %s (heading=%s kept)",
                source,
                node_id,
                self._heading,
            )

        self._at_node = True
        self._next_node = None
        self._active_sector = None

    def _apply_sector_entry(self, sector_id: str, source: str = "VISION") -> None:
        """
        함수이름: _apply_sector_entry
        기능: 차량이 교차로를 벗어나 통로(섹터 ROI)에 진입했을 때 기진입 섹터(active_sector),
              전방 교차로(next_node), 차체 정면 방향(Heading)을 갱신합니다.
        인자:
            sector_id (str): 진입이 확인된 섹터 ID (예: "S_N2_N6")
            source (str): 위치 갱신 출처 태그 문자열 (기본값: "VISION")
        리턴값:
            None: 반환값 없음
        """
        if sector_id == self._active_sector and not self._at_node:
            return

        roi = self.roi_map.sector_rois[sector_id]
        u, v = roi.nodes[0], roi.nodes[1]

        if self._curr_node not in (u, v):
            common = set(self.adjacency[self._curr_node]).intersection({u, v})
            if len(common) == 1:
                bridged = next(iter(common))
                self._apply_node_arrival(bridged, source=f"{source}-BRIDGE")

        if self._curr_node in (u, v):
            other = v if self._curr_node == u else u
            move_dir = cardinal_direction(
                self.config.node_coords, self._curr_node, other
            )

            if move_dir == OPPOSITE_HEADING[self._heading] and self._is_reversing:
                front_node = self._curr_node
                rear_node = other
                self._curr_node = rear_node
                self._next_node = front_node
                self._record_history(rear_node, is_reversing=True)
            else:
                self._heading = move_dir
                self._next_node = other
                self._is_reversing = False

            self._active_sector = sector_id
            self._at_node = False
            logger.info(
                "[POSE:%s] Entered sector %s (curr=%s, next=%s, heading=%s, rev=%s)",
                source,
                sector_id,
                self._curr_node,
                self._next_node,
                self._heading,
                self._is_reversing,
            )

    def crosscheck_mqtt_node(
        self,
        passed_node: Optional[str],
        car_state: Optional[str] = None,
        node_seq: Optional[int] = None,
    ) -> Optional[CrossCheckResult]:
        """
        함수이름: crosscheck_mqtt_node
        기능: 1) 관제 비전에서 파이카 좌표가 들어오는 경우: 비전 노드와 MQTT passed_node 일치 여부를 크로스체크합니다.
              2) 파이카 미학습 모델(비전 좌표 없음) 또는 비전 가림 상태인 경우: 직전 통과 노드(passed_node)와
                 현재 하달된 계획 경로(_planned_nodes)를 결합해 최신 노드, 기진입 섹터(active_sector),
                 차체 방향(Heading)을 지연 없이 결정론적으로 추론·갱신합니다.
        인자:
            passed_node (Optional[str]): 파이카가 보고한 최근 통과 노드 ID (없으면 None)
            car_state (Optional[str]): 함께 수신된 파이카 상태 ("MOVING" | "STOP" | None)
            node_seq (Optional[int]): 교차로 통과 시마다 증가하는 선택적 시퀀스 번호
        리턴값:
            Optional[CrossCheckResult]: 유효한 노드 ID가 입력된 경우 크로스체크/추론 결과 객체, 아니면 None
        """
        with self._lock:
            if car_state == "MOVING" and self._is_reversing:
                self._saw_moving_since_reverse = True

            if not passed_node:
                # 파이카가 노드 통과 시점에만 값을 보내고 주행 중 null을 보내는 경우 재방문 감지를 위해 초기화
                if node_seq is None:
                    self._last_mqtt_node = None
                return None

            node_id = passed_node.strip().upper()
            if node_id not in self.config.node_coords:
                logger.warning("[CROSSCHECK] 알 수 없는 노드 ID 수신: %s", passed_node)
                return None

            # 비전 파이카 탐지가 활성화된 상태: 비전 우선 + 크로스체크 로그 수행
            if self._has_active_vision_agv:
                self._last_mqtt_node = node_id
                if node_seq is not None:
                    self._last_mqtt_seq = node_seq
                vision_node = self._curr_node
                if node_id == vision_node:
                    msg = f"비전-MQTT 위치 일치 ({node_id})"
                    logger.debug("[CROSSCHECK OK] %s", msg)
                    return CrossCheckResult(
                        matched=True,
                        vision_node=vision_node,
                        mqtt_node=node_id,
                        fallback_applied=False,
                        message=msg,
                    )
                msg = f"비전({vision_node}) != MQTT({node_id}) 위치 불일치 감지"
                logger.warning("[CROSSCHECK MISMATCH] %s", msg)
                return CrossCheckResult(
                    matched=False,
                    vision_node=vision_node,
                    mqtt_node=node_id,
                    fallback_applied=False,
                    message=msg,
                )

            # 비전 파이카 좌표가 없는 경우 (파이카 미학습 모델 또는 비전 가림): MQTT 기반 위치 및 기진입 섹터 추론
            if not self.config.mqtt_fallback_on_vision_loss:
                return None

            prev_node = self._curr_node
            is_new_event = self._is_new_mqtt_node_event(node_id, car_state, node_seq)
            self._last_mqtt_node = node_id
            if node_seq is not None:
                self._last_mqtt_seq = node_seq

            if not is_new_event:
                return CrossCheckResult(
                    matched=(node_id == prev_node),
                    vision_node=prev_node,
                    mqtt_node=node_id,
                    fallback_applied=False,
                    message=f"MQTT 기존 통과 노드 유지 ({node_id})",
                )

            self._apply_mqtt_inferred_transition(node_id)
            msg = (
                f"MQTT 기반 위치·기진입 섹터 갱신: {prev_node} -> {self._curr_node} "
                f"(active_sector={self._active_sector}, heading={self._heading})"
            )
            logger.info("[MQTT-POSE] %s", msg)
            return CrossCheckResult(
                matched=(node_id == prev_node),
                vision_node=prev_node,
                mqtt_node=node_id,
                fallback_applied=True,
                message=msg,
            )

    def _is_new_mqtt_node_event(
        self,
        node_id: str,
        car_state: Optional[str],
        node_seq: Optional[int],
    ) -> bool:
        """
        함수이름: _is_new_mqtt_node_event
        기능: 수신된 MQTT passed_node가 이전 주기 패킷의 단순 반복인지, 새로운 교차로 도착 이벤트인지 판별합니다.
        인자:
            node_id (str): 정규화된 수신 노드 ID
            car_state (Optional[str]): 수신된 차량 주행 상태 ("MOVING" | "STOP" | None)
            node_seq (Optional[int]): 교차로 통과 시퀀스 번호 (제공 시 최우선 판별)
        리턴값:
            bool: 새로운 교차로 통과/복귀 이벤트이면 True, 단순 반복 패킷이면 False
        """
        if node_seq is not None:
            return node_seq != self._last_mqtt_seq
        if node_id != self._last_mqtt_node:
            return True
        # 시퀀스 번호 없이 동일 노드로 직선 후진 정지(commands=["P"])한 경우: 후진 주행 후 STOP 전환 시 도착 인정
        if (
            self._is_reversing
            and self._saw_moving_since_reverse
            and car_state == "STOP"
            and self._planned_nodes == [node_id]
            and self._planned_commands == ["P"]
        ):
            return True
        return False

    def _apply_mqtt_inferred_transition(self, node_id: str) -> None:
        """
        함수이름: _apply_mqtt_inferred_transition
        기능: 파이카가 통과 보고한 node_id와 현재 하달된 계획(_planned_nodes, _planned_commands)을 대조하여
              비전 없이도 현재 노드, 다음 진입 섹터(기진입 섹터), 차체 정면 방향(Heading)을 결정론적으로 추론합니다.
        인자:
            node_id (str): 새로 도착/통과가 확인된 교차로 노드 ID
        리턴값:
            None: 반환값 없음
        """
        if node_id not in self._planned_nodes:
            self._apply_node_arrival(node_id, source="MQTT")
            return

        idx = self._planned_nodes.index(node_id)
        cmd_at_node = (
            self._planned_commands[idx] if idx < len(self._planned_commands) else "P"
        )
        remaining_nodes = self._planned_nodes[idx + 1 :]
        remaining_cmds = self._planned_commands[idx + 1 :]

        self._apply_node_arrival(node_id, source="MQTT")
        self._planned_nodes = remaining_nodes
        self._planned_commands = remaining_cmds

        if cmd_at_node == "P" or not remaining_nodes:
            self._is_reversing = False
            self._saw_moving_since_reverse = False
            return

        next_target = remaining_nodes[0]
        if next_target not in self.adjacency[node_id]:
            return

        next_sector = make_sector_id(node_id, next_target)
        if cmd_at_node == "B":
            # 연속 후진 구간 진입 (차체 정면 방향 유지)
            self._is_reversing = True
            self._apply_sector_entry(next_sector, source="MQTT-INFER")
        else:
            # S/L/R 수행 후 다음 계획 섹터로 전진 진입 -> 기진입 섹터 및 Heading 자동 확정!
            self._is_reversing = False
            self._saw_moving_since_reverse = False
            self._apply_sector_entry(next_sector, source="MQTT-INFER")

    def get_pose(self) -> AGVPose:
        """
        함수이름: get_pose
        기능: 스레드 안전하게 현재 추적 중인 파이카의 위치 및 방향 스냅샷(AGVPose)을 반환합니다.
        인자:
            없음
        리턴값:
            AGVPose: 현재 파이카 위치·방향·진입 섹터·통과 이력 불변 객체
        """
        with self._lock:
            return AGVPose(
                curr_node=self._curr_node,
                next_node=self._next_node,
                active_sector=self._active_sector,
                heading=self._heading,
                at_node=self._at_node,
                is_reversing=self._is_reversing,
                node_history=tuple(self._node_history),
            )

    def set_agv_pose_for_test(
        self,
        curr_node: str,
        heading: str,
        next_node: Optional[str] = None,
        is_reversing: bool = False,
        node_history: Optional[Sequence[str]] = None,
    ) -> AGVPose:
        """
        함수이름: set_agv_pose_for_test
        기능: 단위 테스트 및 QA 가상 시뮬레이션에서 파이카의 위치와 방향 상태를 직접 설정합니다.
        인자:
            curr_node (str): 설정할 현재(또는 직전 통과) 교차로 ID
            heading (str): 설정할 차체 정면 방향 ("N" | "S" | "E" | "W")
            next_node (Optional[str]): 섹터 주행 상태일 때 전방 교차로 ID (교차로 위면 None)
            is_reversing (bool): 직선 후진 중 상태 여부 (기본값: False)
            node_history (Optional[Sequence[str]]): 직접 지정할 통과 노드 이력 시퀀스
        리턴값:
            AGVPose: 갱신된 차량 위치·방향 스냅샷 객체
        """
        with self._lock:
            self._curr_node = curr_node
            self._heading = heading
            self._next_node = next_node
            self._is_reversing = is_reversing
            if next_node is not None:
                self._active_sector = make_sector_id(curr_node, next_node)
                self._at_node = False
            else:
                self._active_sector = None
                self._at_node = True
            if node_history is not None:
                self._node_history = list(node_history)
            elif not self._node_history or self._node_history[-1] != curr_node:
                self._node_history.append(curr_node)
            return self.get_pose()

    def set_node_blocked_direct(self, node_id: str, blocked: bool) -> None:
        """
        함수이름: set_node_blocked_direct
        기능: 디바운싱 대기 없이 특정 노드의 차단(BLOCKED/OPEN) 상태를 즉시 강제 설정합니다.
        인자:
            node_id (str): 대상 노드 ID (예: "N6")
            blocked (bool): 차단 여부 (True면 BLOCKED, False면 OPEN)
        리턴값:
            None: 반환값 없음
        """
        with self._lock:
            st = self._node_states[node_id]
            st.blocked = blocked
            st.on_count = 0
            st.off_count = 0

    def set_sector_blocked_direct(self, node_u: str, node_v: str, blocked: bool) -> None:
        """
        함수이름: set_sector_blocked_direct
        기능: 디바운싱 대기 없이 두 인접 노드 사이 섹터의 차단(BLOCKED/OPEN) 상태를 즉시 강제 설정합니다.
        인자:
            node_u (str): 섹터 한쪽 끝 노드 ID
            node_v (str): 섹터 반대쪽 끝 인접 노드 ID
            blocked (bool): 차단 여부 (True면 BLOCKED, False면 OPEN)
        리턴값:
            None: 반환값 없음
        """
        sid = make_sector_id(node_u, node_v)
        with self._lock:
            st = self._sector_states[sid]
            st.blocked = blocked
            st.on_count = 0
            st.off_count = 0

    def is_node_blocked(self, node_id: str) -> bool:
        """
        함수이름: is_node_blocked
        기능: 특정 교차로(노드)가 현재 장애물로 인해 차단(BLOCKED)된 상태인지 조회합니다.
        인자:
            node_id (str): 조회할 노드 ID
        리턴값:
            bool: 차단 상태이면 True, 개방 상태이면 False
        """
        with self._lock:
            return self._node_states[node_id].blocked

    def is_sector_blocked(
        self, sector_id: str, ignore_active_sector: bool = True
    ) -> bool:
        """
        함수이름: is_sector_blocked
        기능: 특정 섹터의 차단 여부를 조회하며, ignore_active_sector=True일 경우 파이카가
              이미 진입하여 주행 중인 섹터는 장애물 차단 판정에서 제외(기진입 섹터 예외)합니다.
        인자:
            sector_id (str): 조회할 섹터 ID (예: "S_N1_N2")
            ignore_active_sector (bool): 기진입 섹터 예외 적용 여부 (기본값: True)
        리턴값:
            bool: 차단된 섹터이면 True, 통행 가능하면 False
        """
        with self._lock:
            if ignore_active_sector and self._active_sector == sector_id:
                return False
            return self._sector_states[sector_id].blocked

    def is_edge_traversable(
        self, node_u: str, node_v: str, ignore_active_sector: bool = True
    ) -> bool:
        """
        함수이름: is_edge_traversable
        기능: 인접한 두 노드(node_u, node_v) 양 끝 교차로와 연결 섹터가 모두 개방되어 통행 가능한지 판정합니다.
        인자:
            node_u (str): 출발 인접 노드 ID
            node_v (str): 도착 인접 노드 ID
            ignore_active_sector (bool): 기진입 섹터 예외 적용 여부 (기본값: True)
        리턴값:
            bool: 두 노드 간 통행이 가능하면 True, 노드 또는 섹터 차단 시 False
        """
        sid = make_sector_id(node_u, node_v)
        with self._lock:
            if self._node_states[node_u].blocked or self._node_states[node_v].blocked:
                return False
            if self.is_sector_blocked(sid, ignore_active_sector=ignore_active_sector):
                return False
            return True

    def get_blocked_nodes(self) -> Set[str]:
        """
        함수이름: get_blocked_nodes
        기능: 현재 차단(BLOCKED) 상태인 모든 교차로 노드 ID 집합을 반환합니다.
        인자:
            없음
        리턴값:
            Set[str]: 차단된 노드 ID 집합
        """
        with self._lock:
            return {nid for nid, st in self._node_states.items() if st.blocked}

    def get_blocked_sectors(self, raw: bool = True) -> Set[str]:
        """
        함수이름: get_blocked_sectors
        기능: 현재 차단(BLOCKED) 상태인 모든 섹터 ID 집합을 반환합니다.
        인자:
            raw (bool): True이면 기진입 섹터를 포함한 실제 비전 차단 전체 집합을 반환하고,
                        False이면 기진입 섹터 예외가 반영된 경로 탐색 기준 차단 집합을 반환합니다.
        리턴값:
            Set[str]: 차단된 섹터 ID 집합
        """
        with self._lock:
            if raw:
                return {sid for sid, st in self._sector_states.items() if st.blocked}
            return {
                sid
                for sid in self._sector_states
                if self.is_sector_blocked(sid, ignore_active_sector=True)
            }
