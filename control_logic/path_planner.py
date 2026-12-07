"""
모듈이름: path_planner.py
역할: 3x4 그리드 그래프에서 BFS 최단 경로를 탐색하고, 파이카가 단일 규칙으로 실행할 수 있는
      통합 명령 구조(start_cmd + 교차로별 1:1 commands)로 변환합니다.
주요구성:
    - PathPlan (데이터클래스): MQTT 전송용 경로 및 명령 시퀀스 불변 구조체
    - PathPlanner (클래스): 전방 최적 경로 탐색 및 차단 시 직전 교차로 후진 복귀 통합 계획 생성기
    - step_command / make_stop_plan (함수): 방위 기반 제어 명령(S/L/R/B) 산출 및 정지 계획 생성 함수
연동모듈:
    - map_graph.py (MapGraph의 통행 가능 여부 및 AGVPose 참조)
    - state_machine.py (FSM 상태별 경로 계산 요청)
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from .map_graph import AGVPose, MapGraph, OPPOSITE_HEADING, cardinal_direction

# ============================================================================
# [상수구역] 차체 정면 방위 기준 90도 좌회전(TURN_LEFT) 및 우회전(TURN_RIGHT) 방위 매핑
# ============================================================================
TURN_LEFT: Dict[str, str] = {"N": "W", "W": "S", "S": "E", "E": "N"}
TURN_RIGHT: Dict[str, str] = {"N": "E", "E": "S", "S": "W", "W": "N"}


def step_command(current_heading: str, target_dir: str) -> Tuple[str, str]:
    """
    함수이름: step_command
    기능: 현재 차체 정면 방향(current_heading)에서 목표 방위(target_dir)로 이동하기 위한
          상대 제어 명령어(S/L/R/B)와 이동 수행 직후의 차체 정면 방향을 계산합니다.
          (180도 반대 방향 이동 시 직선 후진 B를 반환하며 차체 정면 방향을 그대로 유지합니다.)
    인자:
        current_heading (str): 현재 차량 정면 방향 ("N" | "S" | "E" | "W")
        target_dir (str): 이동하려는 인접 노드의 방위 방향 ("N" | "S" | "E" | "W")
    리턴값:
        Tuple[str, str]: (수행할 명령어 문자열, 명령 수행 후 갱신된 차체 정면 방향)
    """
    if target_dir == current_heading:
        return "S", current_heading
    if target_dir == TURN_LEFT[current_heading]:
        return "L", target_dir
    if target_dir == TURN_RIGHT[current_heading]:
        return "R", target_dir
    if target_dir == OPPOSITE_HEADING[current_heading]:
        return "B", current_heading
    raise ValueError(f"유효하지 않은 방향 조합: heading={current_heading}, target={target_dir}")


@dataclass(frozen=True)
class PathPlan:
    """
    클래스이름: PathPlan
    기능: 관제 디바이스에서 파이카로 하달할 주행 또는 정지 명령 묶음을 표현하는 불변 데이터클래스입니다.
    주요속성:
        cmd_type (str): 명령 종류 ("PATH": 주행 경로 하달 | "STOP": 즉시 정지 하달)
        start_cmd (str): 파이카가 메시지 수신 즉시 수행할 초기 동작 ("S" | "L" | "R" | "B" | "P")
        nodes (Tuple[str, ...]): 앞으로 순서대로 통과(또는 후진 경유)할 교차로 노드 ID 튜플
        commands (Tuple[str, ...]): 각 nodes[i] 교차로 감지 시 수행할 1:1 매칭 동작 튜플
        sector_count (int): 현재 위치에서 계획 종료 지점까지 이동해야 할 총 섹터(엣지) 수
        plan_id (Optional[int]): MQTT 규약 v0.7 계획 번호 (PATH 송신 직전에 FSM이 부여, STOP은 항상 None)
        base_node_seq (Optional[int]): 계획 계산 기준이 된 파이카 node_seq (송신 직전 최신값, STOP은 None)
    주요메서드:
        to_payload_dict: MQTT JSON 발행용 딕셔너리 변환
    """

    cmd_type: str
    start_cmd: str
    nodes: Tuple[str, ...]
    commands: Tuple[str, ...]
    sector_count: int
    plan_id: Optional[int] = None
    base_node_seq: Optional[int] = None

    def to_payload_dict(self, timestamp: float) -> Dict[str, object]:
        """
        함수이름: to_payload_dict
        기능: PathPlan 객체를 MQTT JSON 직렬화 규격(agv/control/cmd)에 맞는 딕셔너리로 변환합니다.
        인자:
            timestamp (float): 명령 생성 시각 UNIX 타임스탬프
        리턴값:
            Dict[str, object]: cmd_type, (PATH이면 plan_id, base_node_seq), start_cmd, nodes, commands,
                timestamp가 포함된 페이로드 사전. STOP에는 v0.7 규약대로 plan_id를 넣지 않습니다.
        """
        payload: Dict[str, object] = {"cmd_type": self.cmd_type}
        if self.cmd_type == "PATH" and self.plan_id is not None:
            payload["plan_id"] = int(self.plan_id)
            payload["base_node_seq"] = int(self.base_node_seq or 0)
        payload.update(
            {
                "start_cmd": self.start_cmd,
                "nodes": list(self.nodes),
                "commands": list(self.commands),
                "timestamp": round(timestamp, 3),
            }
        )
        return payload


def make_stop_plan() -> PathPlan:
    """
    함수이름: make_stop_plan
    기능: 파이카를 수신 즉시 정지시키기 위한 STOP 명령 PathPlan 객체를 생성합니다.
    인자:
        없음
    리턴값:
        PathPlan: cmd_type="STOP", start_cmd="P", 빈 nodes/commands를 가진 계획 객체
    """
    return PathPlan(
        cmd_type="STOP",
        start_cmd="P",
        nodes=(),
        commands=(),
        sector_count=0,
    )


class PathPlanner:
    """
    클래스이름: PathPlanner
    기능: MapGraph의 실시간 차단 정보를 바탕으로 BFS 최단 경로를 탐색하고, 차량의 현재 위치(교차로/섹터)와
          차체 정면 방향(Heading)에 맞춰 전진·우회·연속 후진이 일관되게 통합된 PathPlan을 생성하는 클래스입니다.
    주요속성:
        graph (MapGraph): 노드/섹터 통행 가능 여부 및 격자 좌표를 제공하는 맵 그래프 객체
    주요메서드:
        bfs_shortest_path: 두 노드 간 최단 노드 시퀀스 탐색
        is_node_sequence_traversable: 현재 수행 중인 잔여 경로의 유효성 재검증
        build_plan_from_targets: 방문 노드 시퀀스를 (start_cmd, nodes, commands)로 변환
        plan_forward: 전방 진행 기준 최적 경로 계획 산출
        plan_reverse_recovery: 차단 정지 포화 시 직전 교차로 후진 복귀 통합 계획 산출
    """

    def __init__(self, graph: MapGraph) -> None:
        """
        함수이름: __init__
        기능: MapGraph 인스턴스를 참조하는 경로 탐색기를 초기화합니다.
        인자:
            graph (MapGraph): 장애물 및 격자 연결 상태를 보유한 맵 그래프 객체
        리턴값:
            None: 반환값 없음
        """
        self.graph = graph

    def bfs_shortest_path(
        self,
        start_node: str,
        goal_node: Optional[str] = None,
        forbidden_first_neighbor: Optional[str] = None,
        ignore_active_sector: bool = True,
        extra_blocked_sector: Optional[str] = None,
        preferred_first_dir: Optional[str] = None,
    ) -> Optional[List[str]]:
        """
        함수이름: bfs_shortest_path
        기능: 차단된 노드 및 섹터를 제외하고 start_node에서 goal_node까지의 최단 노드 경로를
              너비 우선 탐색(BFS)으로 계산합니다. preferred_first_dir가 주어지면 길이가 같은 최단 경로 중
              시작 노드에서 그 방위로 첫 이동하는 경로를 우선합니다 (시작 노드의 이웃을 그 방위부터 탐색하면
              BFS 각 단계에서 그 갈래가 먼저 발견되므로, 그 방향 최단 경로가 있으면 반드시 그것이 선택됨).
        인자:
            start_node (str): 탐색 시작 교차로 노드 ID
            goal_node (Optional[str]): 목적지 노드 ID (None이면 config.goal_node 사용)
            forbidden_first_neighbor (Optional[str]): 시작 노드에서 첫 이동 시 배제할 인접 노드 ID
            ignore_active_sector (bool): 기진입 섹터 예외 적용 여부 (후진 탈출 탐색 시에는 False)
            extra_blocked_sector (Optional[str]): 1인칭 긴급 정지 등으로 추가 차단 취급할 섹터 ID
            preferred_first_dir (Optional[str]): 첫 이동으로 우선할 방위 ("N"|"S"|"E"|"W", 보통 차체 정면 방향)
        리턴값:
            Optional[List[str]]: 탐색 성공 시 [start_node, ..., goal_node] 리스트, 경로가 없으면 None
        """
        goal = goal_node or self.graph.config.goal_node
        if self.graph.is_node_blocked(start_node) or self.graph.is_node_blocked(goal):
            return None
        if start_node == goal:
            return [start_node]

        from .roi_base import make_sector_id

        queue: deque[str] = deque([start_node])
        parent: Dict[str, Optional[str]] = {start_node: None}

        coords = self.graph.config.node_coords
        while queue:
            curr = queue.popleft()
            neighbors = list(self.graph.adjacency[curr])
            if curr == start_node and preferred_first_dir is not None:
                neighbors.sort(
                    key=lambda n: cardinal_direction(coords, curr, n) != preferred_first_dir
                )
                # 정면 방향 이웃을 먼저 탐색 (같은 길이면 정면 출발 경로 선택)
            for nbr in neighbors:
                if curr == start_node and nbr == forbidden_first_neighbor:
                    continue
                if nbr in parent:
                    continue
                if (
                    extra_blocked_sector is not None
                    and make_sector_id(curr, nbr) == extra_blocked_sector
                ):
                    continue
                if not self.graph.is_edge_traversable(
                    curr, nbr, ignore_active_sector=ignore_active_sector
                ):
                    continue
                parent[nbr] = curr
                if nbr == goal:
                    path: List[str] = []
                    node: Optional[str] = goal
                    while node is not None:
                        path.append(node)
                        node = parent[node]
                    path.reverse()
                    return path
                queue.append(nbr)

        return None

    def is_node_sequence_traversable(
        self,
        pose: AGVPose,
        target_nodes: Sequence[str],
    ) -> bool:
        """
        함수이름: is_node_sequence_traversable
        기능: 현재 차량 위치(pose)에서 기존 계획된 잔여 노드 시퀀스(target_nodes)가
              장애물에 막히지 않고 끝까지 통행 가능한지 검증합니다.
        인자:
            pose (AGVPose): 현재 차량 물리 위치 및 방향 스냅샷
            target_nodes (Sequence[str]): 검증할 잔여 방문 노드 ID 시퀀스
        리턴값:
            bool: 전체 구간 통행이 가능하면 True, 중간에 차단된 노드/섹터가 있으면 False
        """
        if not target_nodes:
            return False

        if pose.at_node:
            full = [pose.curr_node, *target_nodes]
        else:
            first = target_nodes[0]
            if first not in (pose.next_node, pose.curr_node):
                return False
            if self.graph.is_node_blocked(first):
                return False
            full = list(target_nodes)

        for i in range(len(full) - 1):
            if not self.graph.is_edge_traversable(
                full[i], full[i + 1], ignore_active_sector=True
            ):
                return False
        return not self.graph.is_node_blocked(full[-1])

    def build_plan_from_targets(
        self,
        first_step_dir: str,
        target_nodes: Sequence[str],
        current_heading: str,
    ) -> PathPlan:
        """
        함수이름: build_plan_from_targets
        기능: 첫 목표 노드까지의 이동 방위(first_step_dir)와 방문할 교차로 목록(target_nodes)을
              수신 즉시 동작(start_cmd)과 교차로별 1:1 동작 배열(commands)로 일관되게 변환합니다.
        인자:
            first_step_dir (str): 현재 위치에서 target_nodes[0]으로 향하는 방위 ("N"|"S"|"E"|"W")
            target_nodes (Sequence[str]): 순서대로 방문할 교차로 노드 ID 시퀀스
            current_heading (str): 현재 차량 정면 방향 ("N"|"S"|"E"|"W")
        리턴값:
            PathPlan: 변환된 통합 주행 명령 계획 객체
        """
        if not target_nodes:
            return make_stop_plan()

        coords = self.graph.config.node_coords
        start_cmd, heading = step_command(current_heading, first_step_dir)

        commands: List[str] = []
        for idx in range(len(target_nodes)):
            if idx == len(target_nodes) - 1:
                commands.append("P")
            else:
                next_dir = cardinal_direction(
                    coords, target_nodes[idx], target_nodes[idx + 1]
                )
                cmd, heading = step_command(heading, next_dir)
                commands.append(cmd)

        return PathPlan(
            cmd_type="PATH",
            start_cmd=start_cmd,
            nodes=tuple(target_nodes),
            commands=tuple(commands),
            sector_count=len(target_nodes),
        )

    def plan_forward(
        self, pose: AGVPose, goal_node: Optional[str] = None
    ) -> Optional[PathPlan]:
        """
        함수이름: plan_forward
        기능: 현재 차량 위치(교차로 위 또는 섹터 주행 중)를 기준으로 목적지까지의 최적 경로를 탐색합니다.
              섹터 주행 중에는 진입 중인 전방 교차로(next_node)를 기점으로 탐색하며 불필요한 역진 왕복을 배제합니다.
        인자:
            pose (AGVPose): 현재 파이카 위치·방향 스냅샷
            goal_node (Optional[str]): 목적지 노드 ID (None이면 config.goal_node 사용)
        리턴값:
            Optional[PathPlan]: 유효한 경로가 존재하면 PathPlan 객체, 전방 차단 등으로 불가능하면 None
        """
        goal = goal_node or self.graph.config.goal_node
        coords = self.graph.config.node_coords

        if pose.at_node:
            if pose.curr_node == goal:
                return make_stop_plan()
            node_path = self.bfs_shortest_path(
                pose.curr_node, goal, preferred_first_dir=pose.heading
            )
            # 교차로 위: 같은 길이면 차체가 보고 있는 방향으로 출발하는 경로 우선 (INIT_HEADING 반영)
            if not node_path or len(node_path) < 2:
                return None
            first_dir = cardinal_direction(coords, node_path[0], node_path[1])
            return self.build_plan_from_targets(
                first_step_dir=first_dir,
                target_nodes=node_path[1:],
                current_heading=pose.heading,
            )

        if pose.next_node is None or self.graph.is_node_blocked(pose.next_node):
            return None

        node_path = self.bfs_shortest_path(
            start_node=pose.next_node,
            goal_node=goal,
            forbidden_first_neighbor=pose.curr_node,
        )
        if not node_path:
            return None

        forward_dir = cardinal_direction(coords, pose.curr_node, pose.next_node)
        return self.build_plan_from_targets(
            first_step_dir=forward_dir,
            target_nodes=node_path,
            current_heading=pose.heading,
        )

    def plan_reverse_recovery(
        self,
        pose: AGVPose,
        goal_node: Optional[str] = None,
        force_block_active_sector: bool = False,
    ) -> PathPlan:
        """
        함수이름: plan_reverse_recovery
        기능: 차단 정지 포화 또는 기진입 섹터 긴급 정지 포화 시 방금 지나친 직전 교차로(curr_node) 기준으로
              후진 복귀 및 재탐색 통합 경로를 생성합니다. 후진 탈출 대상이 된 섹터로 다시 재진입하지 않도록
              기진입 예외를 해제(ignore_active_sector=False)하여 탐색합니다.
        인자:
            pose (AGVPose): 현재 파이카 위치·방향 스냅샷
            goal_node (Optional[str]): 목적지 노드 ID (None이면 config.goal_node 사용)
            force_block_active_sector (bool): True이면 천장 비전 미감지 상태라도 현재 active_sector를 차단 취급
        리턴값:
            PathPlan: 통합 후진+우회 계획, 직전 노드 후진 정지 계획, 또는 교차로 대기용 STOP 계획
        """
        goal = goal_node or self.graph.config.goal_node
        coords = self.graph.config.node_coords
        extra_blocked = pose.active_sector if force_block_active_sector else None

        if not pose.at_node and pose.next_node is not None:
            reverse_dir = cardinal_direction(coords, pose.next_node, pose.curr_node)
            escape_path = self.bfs_shortest_path(
                pose.curr_node,
                goal,
                ignore_active_sector=False,
                extra_blocked_sector=extra_blocked,
            )
            if escape_path and len(escape_path) >= 2:
                return self.build_plan_from_targets(
                    first_step_dir=reverse_dir,
                    target_nodes=escape_path,
                    current_heading=pose.heading,
                )
            return self.build_plan_from_targets(
                first_step_dir=reverse_dir,
                target_nodes=[pose.curr_node],
                current_heading=pose.heading,
            )

        escape_path = self.bfs_shortest_path(
            pose.curr_node,
            goal,
            ignore_active_sector=False,
            extra_blocked_sector=extra_blocked,
        )
        if escape_path and len(escape_path) >= 2:
            first_dir = cardinal_direction(coords, escape_path[0], escape_path[1])
            return self.build_plan_from_targets(
                first_step_dir=first_dir,
                target_nodes=escape_path[1:],
                current_heading=pose.heading,
            )

        if (
            self.graph.config.isolated_retreat_to_start
            and len(pose.node_history) >= 2
            and pose.curr_node != self.graph.config.start_node
        ):
            prev_node = pose.node_history[-2]
            if (
                prev_node in self.graph.adjacency[pose.curr_node]
                and not self.graph.is_node_blocked(prev_node)
            ):
                rev_dir = cardinal_direction(coords, pose.curr_node, prev_node)
                return self.build_plan_from_targets(
                    first_step_dir=rev_dir,
                    target_nodes=[prev_node],
                    current_heading=pose.heading,
                )

        return make_stop_plan()
