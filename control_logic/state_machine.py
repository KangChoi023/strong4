"""
모듈이름: state_machine.py
역할: 맵 장애물 변화와 링버퍼 상태(정지 포화·통신 복원)를 종합하여 관제 6단계 상태 머신
      (IDLE / NORMAL / DETOUR_WAIT / BLOCKED_WAIT / REVERSING / ARRIVED)을 제어하고 명령 발행을 결정합니다.
주요구성:
    - FSMState (열거형 클래스): 관제 제어기의 6가지 운용 상태 상수 정의
    - StepOutput (데이터클래스): 단일 제어 루프 스텝의 전이 결과 및 발행 명령 요약 구조체
    - ControlStateMachine (클래스): 상태별 경로 판단, 우회/차단 대기, 통합 후진 복귀를 수행하는 핵심 제어기
연동모듈:
    - map_graph.py, path_planner.py, ring_buffer.py (상태 입력 및 경로 계산)
    - plan_tracker.py (MQTT 규약 v0.7 plan_id 발급, 적용·거부·유실 확인 및 재계산/연속 실패 STOP)
    - main.py (ControlOrchestrator에서 매 프레임 step 호출)
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import logging
import time
from typing import Callable, List, Optional

from .config import ControlConfig
from .map_graph import AGVPose, MapGraph
from .path_planner import PathPlan, PathPlanner, make_stop_plan
from .plan_tracker import REJECT_TURN, PendingPlan, PlanConfirmTracker
from .ring_buffer import RingBufferSnapshot, StatusRingBuffer

logger = logging.getLogger(__name__)


class FSMState(str, Enum):
    """
    클래스이름: FSMState
    기능: 자율주행 관제 시스템의 운용 단계를 명확히 구분하기 위한 문자열 기반 열거형(Enum) 클래스입니다.
    주요속성:
        IDLE (str): 관제 시작 전 초기 대기 상태
        NORMAL (str): 정상 최적 경로 전진 주행 상태
        DETOUR_WAIT (str): +DETOUR_THRESHOLD 이상 우회 발생 시 정지 후 장애물 해소를 기다리는 대기 상태
        BLOCKED_WAIT (str): 전방 경로 완전 차단 시 정지 후 개방 또는 후진 전환을 기다리는 대기 상태
        REVERSING (str): 직전 교차로 후진 복귀 및 통합 우회 경로를 수행 중인 상태
        ARRIVED (str): 고정 목적지(GOAL_NODE) 도착이 완료된 종료 상태
    """

    IDLE = "IDLE"
    NORMAL = "NORMAL"
    DETOUR_WAIT = "DETOUR_WAIT"
    BLOCKED_WAIT = "BLOCKED_WAIT"
    REVERSING = "REVERSING"
    ARRIVED = "ARRIVED"


@dataclass(frozen=True)
class StepOutput:
    """
    클래스이름: StepOutput
    기능: 관제 FSM의 단일 주기 실행(start 또는 step) 결과를 외부 루프와 로거/시각화기에 전달하는 불변 데이터클래스입니다.
    주요속성:
        prev_state (FSMState): 스텝 수행 직전의 FSM 상태
        curr_state (FSMState): 스텝 수행 직후의 현재 FSM 상태
        dispatched_plan (Optional[PathPlan]): 이번 스텝에서 새로 발행된 명령 계획 (발행이 없으면 None)
        pose (AGVPose): 판정 기준이 된 파이카 물리 위치·방향 스냅샷
        ring_snapshot (RingBufferSnapshot): 판정 기준이 된 링버퍼 상태 스냅샷
        reason (str): 전이 또는 유지 사유를 나타내는 요약 코드 문자열
    """

    prev_state: FSMState
    curr_state: FSMState
    dispatched_plan: Optional[PathPlan]
    pose: AGVPose
    ring_snapshot: RingBufferSnapshot
    reason: str


class ControlStateMachine:
    """
    클래스이름: ControlStateMachine
    기능: 비전 맵 변화와 파이카 링버퍼 상태를 결합하여 동일 거리 즉시 전환, +2 우회 정지 대기,
          완전 차단 후진 복귀, 통신 복원 재전송 등 모든 관제 의사결정을 수행하는 상태 머신 클래스입니다.
    주요속성:
        config (ControlConfig): 우회 임계값 등 튜닝 파라미터 설정 객체
        graph (MapGraph): 실시간 맵 및 차량 위치 추적 객체
        planner (PathPlanner): BFS 최단 경로 및 통합 명령 변환기
        ring_buffer (StatusRingBuffer): 정지 포화 및 통신 상태 감시 링버퍼
        state (FSMState): 현재 활성화된 FSM 상태
        last_dispatched_plan (Optional[PathPlan]): 가장 마지막으로 파이카에 전송한 명령 계획
        _active_plan_nodes (List[str]): 현재 수행 중인 경로에서 아직 통과하지 않은 잔여 노드 목록
        _pending_detour_plan (Optional[PathPlan]): DETOUR_WAIT 중 보류해 둔 우회 경로 계획
        plan_tracker (PlanConfirmTracker): v0.7 plan_id 발급 및 적용·거부·유실 확인기
        _giveup_hold (bool): 계획 연속 실패로 STOP을 보낸 뒤 정지 확인(링버퍼 STOP 포화)까지 새 계획 송신을 보류 중인지
    주요메서드:
        start: 초기 경로 계산 및 주행 관제 시작
        step: 매 주기 상태 판단 및 전이 수행
        active_plan_nodes: 잔여 계획 노드 리스트 조회 프로퍼티
    """

    def __init__(
        self,
        config: ControlConfig,
        graph: MapGraph,
        planner: PathPlanner,
        ring_buffer: StatusRingBuffer,
        on_dispatch: Optional[Callable[[PathPlan, float], None]] = None,
        plan_tracker: Optional[PlanConfirmTracker] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: 관제 상태 머신(FSM)을 IDLE 상태로 초기화하고 맵·탐색기·링버퍼·명령 송신 콜백을 연결합니다.
        인자:
            config (ControlConfig): 관제 하이퍼파라미터 설정 객체
            graph (MapGraph): 3x4 맵 및 차량 위치 추적 객체
            planner (PathPlanner): BFS 경로 탐색 및 명령 변환기
            ring_buffer (StatusRingBuffer): 파이카 상태/통신 감시 링버퍼
            on_dispatch (Optional[Callable[[PathPlan, float], None]]): 명령 발행 시 호출할 전송 콜백 함수
            plan_tracker (Optional[PlanConfirmTracker]): 외부 공유 계획 확인기 (None이면 설정값으로 자체 생성)
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self.graph = graph
        self.planner = planner
        self.ring_buffer = ring_buffer
        self._on_dispatch = on_dispatch

        self.state: FSMState = FSMState.IDLE
        self.last_dispatched_plan: Optional[PathPlan] = None
        self._active_plan_nodes: List[str] = []

        self._pending_detour_plan: Optional[PathPlan] = None
        self._detour_baseline_sectors: int = 0

        self.plan_tracker: PlanConfirmTracker = plan_tracker or PlanConfirmTracker(
            ack_timeout=config.plan_ack_timeout,
            max_failures=config.plan_max_failures,
            confirm_enabled=config.plan_confirm_enabled,
        )
        self._giveup_hold: bool = False

    @property
    def active_plan_nodes(self) -> List[str]:
        """
        함수이름: active_plan_nodes
        기능: 현재 수행 중인 경로에서 아직 통과하지 않고 남아 있는 목표 노드 리스트 복사본을 반환합니다.
        인자:
            없음
        리턴값:
            List[str]: 잔여 방문 예정 노드 ID 리스트
        """
        return list(self._active_plan_nodes)

    def start(self, now: Optional[float] = None) -> StepOutput:
        """
        함수이름: start
        기능: 관제 시작 시 출발 위치에서 초기 최적 경로를 계산하여 즉시 발행하고 주행 상태로 진입합니다.
        인자:
            now (Optional[float]): 기준 타임스탬프 (None이면 현재 시각 사용)
        리턴값:
            StepOutput: 초기 상태 전이 및 발행된 계획이 담긴 스텝 결과 객체
        """
        ts = time.time() if now is None else float(now)
        prev = self.state
        pose = self.graph.get_pose()
        snap = self.ring_buffer.snapshot(ts)

        if pose.at_node and pose.curr_node == self.config.goal_node:
            self._transition(FSMState.ARRIVED, "이미 목적지에 위치함")
            return StepOutput(prev, self.state, None, pose, snap, "ALREADY_AT_GOAL")

        plan = self.planner.plan_forward(pose)
        if plan is not None and plan.cmd_type == "PATH":
            if plan.start_cmd == "B":
                self._transition(FSMState.REVERSING, "초기 출발 경로가 후방 시작 포함")
            else:
                self._transition(FSMState.NORMAL, "초기 최적 경로 출발")
            self._dispatch(plan, ts)
            return StepOutput(prev, self.state, plan, self.graph.get_pose(), snap, "INITIAL_PATH")

        stop_plan = make_stop_plan()
        self.ring_buffer.reset_wait_saturation()
        self._transition(FSMState.BLOCKED_WAIT, "초기 출발 경로 차단됨 -> 대기")
        self._dispatch(stop_plan, ts)
        return StepOutput(prev, self.state, stop_plan, pose, snap, "INITIAL_BLOCKED")

    def step(
        self,
        map_changed: bool = False,
        poll_ring_buffer: bool = True,
        now: Optional[float] = None,
    ) -> StepOutput:
        """
        함수이름: step
        기능: 매 제어 주기마다 호출되어 링버퍼 갱신, 목적지 도착 확인, 통신 복원 처리 및
              현재 FSM 상태별 경로 제어/전이 로직을 수행합니다.
        인자:
            map_changed (bool): 이번 프레임에 장애물 맵 상태 변화가 발생했는지 여부 (기본값: False)
            poll_ring_buffer (bool): 이번 호출에서 링버퍼 tick()을 수행할지 여부 (기본값: True)
            now (Optional[float]): 기준 타임스탬프 (None이면 현재 시각 사용)
        리턴값:
            StepOutput: 상태 전이 전/후 정보 및 발행된 명령이 포함된 실행 결과 객체
        """
        ts = time.time() if now is None else float(now)
        prev_state = self.state

        if self.state == FSMState.IDLE:
            return self.start(now=ts)

        snap = (
            self.ring_buffer.tick(ts)
            if poll_ring_buffer
            else self.ring_buffer.snapshot(ts)
        )
        pose = self.graph.get_pose()

        if (
            self.state != FSMState.ARRIVED
            and pose.at_node
            and pose.curr_node == self.config.goal_node
        ):
            self._active_plan_nodes.clear()
            self._pending_detour_plan = None
            self.plan_tracker.clear_pending()
            self._transition(FSMState.ARRIVED, f"목적지 {self.config.goal_node} 도착 완료")
            return StepOutput(prev_state, self.state, None, pose, snap, "GOAL_ARRIVED")

        if self.state == FSMState.ARRIVED:
            return StepOutput(prev_state, self.state, None, pose, snap, "ARRIVED_HOLD")

        self._sync_plan_progress(pose)

        # [v0.7] 보낸 계획의 적용·거부·유실 확인 (거부/유실이면 최신 위치 기준 재계산, 연속 실패면 STOP)
        plan_out = self._check_plan_confirmation(prev_state, snap, ts)
        if plan_out is not None:
            return plan_out
        pose = self.graph.get_pose()

        if snap.reconnected_just_now:
            self._giveup_hold = False
            return self._handle_reconnected(prev_state, pose, snap, ts)

        if self._giveup_hold:
            if not snap.is_stop_saturated:
                return StepOutput(prev_state, self.state, None, pose, snap, "PLAN_GIVEUP_HOLD")
            self._giveup_hold = False
            self.ring_buffer.reset_wait_saturation()
            logger.info("[PLAN] 연속 실패 STOP 후 파이카 정지 확인 -> 계획 송신 재개")

        if self.state == FSMState.NORMAL:
            return self._step_normal(prev_state, pose, snap, map_changed, ts)
        if self.state == FSMState.DETOUR_WAIT:
            return self._step_detour_wait(prev_state, pose, snap, ts)
        if self.state == FSMState.BLOCKED_WAIT:
            return self._step_blocked_wait(prev_state, pose, snap, ts)
        if self.state == FSMState.REVERSING:
            return self._step_reversing(prev_state, pose, snap, map_changed, ts)

        return StepOutput(prev_state, self.state, None, pose, snap, "NOOP")

    def _handle_reconnected(
        self,
        prev_state: FSMState,
        pose: AGVPose,
        snap: RingBufferSnapshot,
        ts: float,
    ) -> StepOutput:
        """
        함수이름: _handle_reconnected
        기능: 통신 두절 후 파이카로부터 상태 메시지가 재수신(RECONNECTED)된 직후 현재 위치 기준으로
              경로를 즉시 재계산하여 전송합니다.
        인자:
            prev_state (FSMState): 스텝 시작 시점의 이전 FSM 상태
            pose (AGVPose): 현재 파이카 위치·방향 스냅샷
            snap (RingBufferSnapshot): 현재 링버퍼 스냅샷
            ts (float): 명령 발행 타임스탬프
        리턴값:
            StepOutput: 복원 처리 후 상태 및 발행 명령이 담긴 결과 객체
        """
        return self._replan_from_current(prev_state, pose, snap, ts, "통신 복원(RECONNECTED)", "RECONNECTED")

    def _replan_from_current(
        self,
        prev_state: FSMState,
        pose: AGVPose,
        snap: RingBufferSnapshot,
        ts: float,
        reason: str,
        tag_prefix: str,
    ) -> StepOutput:
        """
        함수이름: _replan_from_current
        기능: 현재 위치 기준으로 경로를 다시 계산해 전송합니다. 전방 경로 -> 후진 복귀 경로 -> STOP 순으로 시도합니다.
              (통신 복원, v0.7 계획 거부·유실 후 재계산이 공통으로 사용)
        인자:
            prev_state (FSMState): 스텝 시작 시점의 이전 FSM 상태
            pose (AGVPose): 현재 파이카 위치·방향 스냅샷
            snap (RingBufferSnapshot): 현재 링버퍼 스냅샷
            ts (float): 명령 발행 타임스탬프
            reason (str): 로그용 재계산 사유
            tag_prefix (str): StepOutput 이벤트 태그 접두어 (예: "RECONNECTED" -> "RECONNECTED_PATH")
        리턴값:
            StepOutput: 재계산 결과 상태 및 발행 명령이 담긴 결과 객체
        """
        self._pending_detour_plan = None
        fwd = self.planner.plan_forward(pose)
        if fwd is not None and fwd.cmd_type == "PATH":
            next_st = FSMState.REVERSING if fwd.start_cmd == "B" else FSMState.NORMAL
            self._transition(next_st, f"{reason} -> 즉시 경로 재전송")
            self._dispatch(fwd, ts)
            return StepOutput(prev_state, self.state, fwd, self.graph.get_pose(), snap, f"{tag_prefix}_PATH")

        rev = self.planner.plan_reverse_recovery(pose)
        if rev.cmd_type == "PATH":
            self._transition(FSMState.REVERSING, f"{reason} -> 후진 복귀 경로 전송")
            self._dispatch(rev, ts)
            return StepOutput(prev_state, self.state, rev, self.graph.get_pose(), snap, f"{tag_prefix}_REVERSE")

        stop_plan = make_stop_plan()
        self.ring_buffer.reset_wait_saturation()
        self._transition(FSMState.BLOCKED_WAIT, f"{reason} -> 경로 없음 정지 대기")
        self._dispatch(stop_plan, ts)
        return StepOutput(prev_state, self.state, stop_plan, pose, snap, f"{tag_prefix}_BLOCKED")

    def _check_plan_confirmation(
        self,
        prev_state: FSMState,
        snap: RingBufferSnapshot,
        ts: float,
    ) -> Optional[StepOutput]:
        """
        함수이름: _check_plan_confirmation
        기능: MQTT 규약 v0.7 C4에 따라 확인 대기 중인 계획을 판정합니다.
              - 적용(상태 plan_id 일치): 연속 실패 0으로 초기화, 그대로 진행
              - 거부(STALE_BASE_NODE_SEQ / TURN_OUTSIDE_JUNCTION) 또는 유실(2.5초 미반영):
                위치 추적을 송신 직전 상태로 되돌리고 그 뒤 받은 상태를 다시 적용한 다음 최신 위치 기준으로 재계산
                (유실이면서 그 사이 파이카가 교차로를 지나지 않았으면 같은 계획을 새 번호로 재전송)
              - BUSY_JUNCTION_ENTRY: 교차로를 지난 다음 상태(node_seq 증가)를 받은 뒤 재계산
              - 연속 실패가 PLAN_MAX_FAILURES에 도달하면 STOP 전송 후 정지 확인까지 대기
        인자:
            prev_state (FSMState): 스텝 시작 시점의 이전 FSM 상태
            snap (RingBufferSnapshot): 현재 링버퍼 스냅샷
            ts (float): 기준 타임스탬프
        리턴값:
            Optional[StepOutput]: 재전송/재계산/STOP을 수행했으면 결과 객체, 계속 진행하면 None
        """
        tracker = self.plan_tracker
        with tracker.lock:
            event = tracker.poll(ts)
            if event is None:
                return None
            pend = event.pending
            if event.kind == "APPLIED":
                logger.info("[PLAN] plan_id=%s 적용 확인", pend.plan.plan_id)
                return None
            resend_same = (
                event.kind == "LOST"
                and tracker.latest_node_seq == (pend.plan.base_node_seq or 0)
            )
            self._rollback_tracking(pend)

        logger.warning(
            "[PLAN] plan_id=%s %s (reason=%s, 연속 실패 %d/%d)",
            pend.plan.plan_id, event.kind, event.reason, event.failures, tracker.max_failures,
        )
        if event.reason == REJECT_TURN:
            logger.error(
                "[PLAN] !!! TURN_OUTSIDE_JUNCTION: 섹터 위 차량에 회전(start_cmd=%s)을 지시함 - 관제 위치 추적 점검 필요 !!!",
                pend.plan.start_cmd,
            )

        if event.failures >= tracker.max_failures:
            tracker.reset_failures()
            self._pending_detour_plan = None
            self._active_plan_nodes.clear()
            self.ring_buffer.reset_wait_saturation()
            self._giveup_hold = True
            self._transition(
                FSMState.BLOCKED_WAIT,
                f"계획 연속 {event.failures}회 실패 -> STOP 전송 후 정지 확인 대기",
            )
            stop_plan = make_stop_plan()
            self._dispatch(stop_plan, ts)
            return StepOutput(prev_state, self.state, stop_plan, self.graph.get_pose(), snap, "PLAN_GIVEUP_STOP")

        if resend_same:
            plan = replace(pend.plan, plan_id=None, base_node_seq=None)
            self._dispatch(plan, ts)
            return StepOutput(prev_state, self.state, plan, self.graph.get_pose(), snap, "PLAN_RESEND")

        return self._replan_from_current(
            prev_state, self.graph.get_pose(), snap, ts, f"계획 {event.kind}({event.reason})", "PLAN_REPLAN"
        )

    def _rollback_tracking(self, pend: PendingPlan) -> None:
        """
        함수이름: _rollback_tracking
        기능: 파이카가 받지 않은(거부·유실) 계획 때문에 미리 바뀐 위치 추적 상태를 송신 직전으로 되돌리고,
              송신 이후 받은 상태 메시지를 실제 실행 중인 기존 계획 기준으로 다시 적용합니다.
              (호출 측에서 plan_tracker.lock을 잡은 상태로 호출해야 새 상태 수신과 섞이지 않습니다.)
        인자:
            pend (PendingPlan): 거부·유실 판정된 대기 계획
        리턴값:
            None: 반환값 없음
        """
        self.graph.import_tracking_state(pend.graph_state)
        for msg in pend.statuses:
            self.graph.crosscheck_mqtt_node(
                msg.passed_node, car_state=msg.state, node_seq=msg.node_seq
            )

    def _step_normal(
        self,
        prev_state: FSMState,
        pose: AGVPose,
        snap: RingBufferSnapshot,
        map_changed: bool,
        ts: float,
    ) -> StepOutput:
        """
        함수이름: _step_normal
        기능: 정상 주행(NORMAL) 상태에서 두 가지 상황을 이원화하여 제어합니다.
              1) 기진입 섹터 긴급 정지: 파이카가 현재 주행 중인 섹터 내 장애물을 만나 스스로 멈추더라도
                 링버퍼가 STOP으로 가득 차기 전까지는 개입하지 않아 치워지면 기존 경로로 진행시키고,
                 STOP 포화 달성 시 해당 기진입 섹터를 차단 포함하여 직전 교차로 후진+우회 경로를 즉시 전송합니다.
              2) 진입 전 전방 섹터 차단: 아직 진입하지 않은 앞쪽 경로가 붉게 변하면 즉시 재탐색하여
                 +0 대안 경로는 즉시 전환, +2 이상 우회는 P 전송 후 DETOUR_WAIT, 완전 차단은 BLOCKED_WAIT으로 전이합니다.
        인자:
            prev_state (FSMState): 이전 FSM 상태
            pose (AGVPose): 현재 차량 위치·방향 스냅샷
            snap (RingBufferSnapshot): 현재 링버퍼 스냅샷
            map_changed (bool): 맵 장애물 상태 변경 여부
            ts (float): 기준 타임스탬프
        리턴값:
            StepOutput: NORMAL 상태 판단 결과 객체
        """
        # [1] 기진입 섹터 내부 1인칭 긴급 정지 -> 링버퍼 STOP 포화 시점에만 후진+우회 발동
        if snap.is_stop_saturated and not pose.at_node and pose.active_sector is not None:
            rev_plan = self.planner.plan_reverse_recovery(
                pose, force_block_active_sector=True
            )
            if rev_plan.cmd_type == "PATH":
                self.ring_buffer.reset_wait_saturation()
                self._transition(
                    FSMState.REVERSING,
                    f"기진입 섹터({pose.active_sector}) 긴급 정지 STOP 포화 -> 후진+우회 즉시 전송: {rev_plan.nodes}",
                )
                self._dispatch(rev_plan, ts)
                return StepOutput(
                    prev_state,
                    self.state,
                    rev_plan,
                    self.graph.get_pose(),
                    snap,
                    "ACTIVE_SECTOR_STOP_REVERSE",
                )

        # [2] 진입 전 전방 경로의 유효성 검사 (기진입 섹터는 ignore_active_sector=True로 무시됨)
        current_valid = self.planner.is_node_sequence_traversable(
            pose, self._active_plan_nodes
        )
        if not map_changed and current_valid:
            return StepOutput(prev_state, self.state, None, pose, snap, "NORMAL_KEEP")

        best_forward = self.planner.plan_forward(pose)

        if best_forward is None:
            stop_plan = make_stop_plan()
            self._active_plan_nodes.clear()
            self.ring_buffer.reset_wait_saturation()
            self._transition(
                FSMState.BLOCKED_WAIT, "전방 경로 또는 다음 교차로 차단 -> 즉시 정지"
            )
            self._dispatch(stop_plan, ts)
            return StepOutput(prev_state, self.state, stop_plan, pose, snap, "ENTER_BLOCKED_WAIT")

        baseline = len(self._active_plan_nodes) if self._active_plan_nodes else best_forward.sector_count

        if current_valid and best_forward.sector_count >= baseline:
            return StepOutput(prev_state, self.state, None, pose, snap, "NORMAL_UNCHANGED_OPTIMAL")

        delta = best_forward.sector_count - baseline
        if delta >= self.config.detour_threshold:
            self._pending_detour_plan = best_forward
            self._detour_baseline_sectors = baseline
            stop_plan = make_stop_plan()
            self.ring_buffer.reset_wait_saturation()
            self._transition(
                FSMState.DETOUR_WAIT,
                f"우회 경로 감지 (+{delta} 섹터 >= {self.config.detour_threshold}) -> 정지 후 대기",
            )
            self._dispatch(stop_plan, ts)
            return StepOutput(prev_state, self.state, stop_plan, pose, snap, "ENTER_DETOUR_WAIT")

        next_st = FSMState.REVERSING if best_forward.start_cmd == "B" else FSMState.NORMAL
        if next_st != self.state:
            self._transition(next_st, "경로 변경(후방 시작 포함)")
        else:
            logger.info("[FSM] 동일/단축 거리 경로 즉시 갱신: %s", best_forward.nodes)
        self._dispatch(best_forward, ts)
        return StepOutput(prev_state, self.state, best_forward, self.graph.get_pose(), snap, "IMMEDIATE_REROUTE")

    def _step_detour_wait(
        self,
        prev_state: FSMState,
        pose: AGVPose,
        snap: RingBufferSnapshot,
        ts: float,
    ) -> StepOutput:
        """
        함수이름: _step_detour_wait
        기능: 우회 대기(DETOUR_WAIT) 상태에서 경로가 개선되면 즉시 출발하고, 개선 없이 링버퍼가
              STOP으로 포화되면 보류해 둔 우회 경로를 전송하여 주행을 재개합니다.
        인자:
            prev_state (FSMState): 이전 FSM 상태
            pose (AGVPose): 현재 차량 위치·방향 스냅샷
            snap (RingBufferSnapshot): 현재 링버퍼 스냅샷
            ts (float): 기준 타임스탬프
        리턴값:
            StepOutput: DETOUR_WAIT 상태 판단 결과 객체
        """
        best_forward = self.planner.plan_forward(pose)

        if best_forward is None:
            self._pending_detour_plan = None
            self._active_plan_nodes.clear()
            self._transition(
                FSMState.BLOCKED_WAIT, "우회 대기 중 전방 완전 차단 발생 -> BLOCKED_WAIT 전환"
            )
            if snap.is_stop_saturated:
                return self._trigger_reverse_from_blocked(prev_state, pose, snap, ts)
            return StepOutput(prev_state, self.state, None, pose, snap, "ESCALATE_TO_BLOCKED_WAIT")

        delta = best_forward.sector_count - self._detour_baseline_sectors
        if delta < self.config.detour_threshold:
            self._pending_detour_plan = None
            self.ring_buffer.reset_wait_saturation()
            # [2026-12-09] 대기 중 쌓인 STOP 기록을 비움. 남겨 두면 다음 판단에서 '섹터 안 비상정지'로 오인해
            #   지금 섹터를 막힌 것으로 강제하고 후진·우회 경로로 덮어씀
            next_st = FSMState.REVERSING if best_forward.start_cmd == "B" else FSMState.NORMAL
            self._transition(next_st, "우회 대기 중 장애물 해소 -> 개선 경로 즉시 전송")
            self._dispatch(best_forward, ts)
            return StepOutput(prev_state, self.state, best_forward, self.graph.get_pose(), snap, "DETOUR_CLEARED")

        self._pending_detour_plan = best_forward

        if snap.is_stop_saturated:
            detour_plan = self._pending_detour_plan
            self._pending_detour_plan = None
            self.ring_buffer.reset_wait_saturation()
            # [2026-12-09] 관제가 세운 정지(STOP 포화)를 다음 판단에서 '섹터 안 비상정지'로 오인하지 않도록 비움
            next_st = FSMState.REVERSING if detour_plan.start_cmd == "B" else FSMState.NORMAL
            self._transition(next_st, "STOP 포화 도달 -> 보류된 우회 경로 전송")
            self._dispatch(detour_plan, ts)
            return StepOutput(prev_state, self.state, detour_plan, self.graph.get_pose(), snap, "DETOUR_DISPATCHED")

        return StepOutput(prev_state, self.state, None, pose, snap, "DETOUR_WAITING")

    def _step_blocked_wait(
        self,
        prev_state: FSMState,
        pose: AGVPose,
        snap: RingBufferSnapshot,
        ts: float,
    ) -> StepOutput:
        """
        함수이름: _step_blocked_wait
        기능: 완전 차단 대기(BLOCKED_WAIT) 상태에서 경로가 열리면 즉시 출발하고,
              링버퍼가 STOP으로 포화되면 직전 통과 교차로 기준 통합 후진 복귀를 트리거합니다.
        인자:
            prev_state (FSMState): 이전 FSM 상태
            pose (AGVPose): 현재 차량 위치·방향 스냅샷
            snap (RingBufferSnapshot): 현재 링버퍼 스냅샷
            ts (float): 기준 타임스탬프
        리턴값:
            StepOutput: BLOCKED_WAIT 상태 판단 결과 객체
        """
        best_forward = self.planner.plan_forward(pose)
        if best_forward is not None and best_forward.cmd_type == "PATH":
            self.ring_buffer.reset_wait_saturation()
            # [2026-12-09] 대기 중 쌓인 STOP 기록을 비움 ('섹터 안 비상정지' 오인 방지)
            if best_forward.start_cmd == "B":
                self._transition(
                    FSMState.REVERSING, "차단 대기 중 후방 경유 경로 개방 -> 즉시 후진+우회 출발"
                )
            else:
                self._transition(
                    FSMState.NORMAL, "차단 대기 중 전방 경로 개방 -> 즉시 출발"
                )
            self._dispatch(best_forward, ts)
            return StepOutput(prev_state, self.state, best_forward, self.graph.get_pose(), snap, "BLOCKED_CLEARED")

        if snap.is_stop_saturated:
            return self._trigger_reverse_from_blocked(prev_state, pose, snap, ts)

        return StepOutput(prev_state, self.state, None, pose, snap, "BLOCKED_WAITING")

    def _trigger_reverse_from_blocked(
        self,
        prev_state: FSMState,
        pose: AGVPose,
        snap: RingBufferSnapshot,
        ts: float,
    ) -> StepOutput:
        """
        함수이름: _trigger_reverse_from_blocked
        기능: 정지 포화된 차단 상태에서 후진 복귀 경로를 계산하여 REVERSING 상태로 전환 및 전송합니다.
        인자:
            prev_state (FSMState): 이전 FSM 상태
            pose (AGVPose): 현재 차량 위치·방향 스냅샷
            snap (RingBufferSnapshot): 현재 링버퍼 스냅샷
            ts (float): 기준 타임스탬프
        리턴값:
            StepOutput: 후진 복귀 명령 전송 또는 고립 대기 유지 결과 객체
        """
        rev_plan = self.planner.plan_reverse_recovery(pose)
        if rev_plan.cmd_type == "PATH":
            self.ring_buffer.reset_wait_saturation()
            self._transition(
                FSMState.REVERSING,
                f"STOP 포화 -> 직전 교차로({pose.curr_node}) 기준 후진 경로 전송: {rev_plan.nodes}",
            )
            self._dispatch(rev_plan, ts)
            return StepOutput(prev_state, self.state, rev_plan, self.graph.get_pose(), snap, "ENTER_REVERSING")

        return StepOutput(prev_state, self.state, None, pose, snap, "ISOLATED_HOLD_AT_NODE")

    def _step_reversing(
        self,
        prev_state: FSMState,
        pose: AGVPose,
        snap: RingBufferSnapshot,
        map_changed: bool,
        ts: float,
    ) -> StepOutput:
        """
        함수이름: _step_reversing
        기능: 후진 복귀/탈출(REVERSING) 중 전진 섹터 진입 시 NORMAL로 복귀하고,
              완전 고립 복귀 노드 도착 시 BLOCKED_WAIT으로 전환하며, 후진 중 장애물 변동 시
              우회 대기(+2) 없이 최적 경로를 즉시 재전송합니다.
        인자:
            prev_state (FSMState): 이전 FSM 상태
            pose (AGVPose): 현재 차량 위치·방향 스냅샷
            snap (RingBufferSnapshot): 현재 링버퍼 스냅샷
            map_changed (bool): 맵 장애물 상태 변경 여부
            ts (float): 기준 타임스탬프
        리턴값:
            StepOutput: REVERSING 상태 판단 결과 객체
        """
        is_isolated_park_plan = (
            bool(self._active_plan_nodes)
            and self._active_plan_nodes[-1] != self.config.goal_node
        )
        if is_isolated_park_plan:
            target_park_node = self._active_plan_nodes[-1]
            if map_changed:
                new_rev = self.planner.plan_reverse_recovery(pose)
                if new_rev.cmd_type == "PATH" and new_rev.nodes[-1] == self.config.goal_node:
                    logger.info("[FSM] 고립 후진 중 경로 개방 -> 통합 우회 경로 즉시 전송")
                    self._dispatch(new_rev, ts)
                    return StepOutput(prev_state, self.state, new_rev, self.graph.get_pose(), snap, "REVERSING_PATH_OPENED")

            if pose.at_node and pose.curr_node == target_park_node:
                self._active_plan_nodes.clear()
                self.ring_buffer.reset_wait_saturation()
                self._transition(
                    FSMState.BLOCKED_WAIT,
                    f"완전 고립 복귀 노드({target_park_node}) 도착 -> 경로 개방 대기",
                )
                fwd = self.planner.plan_forward(pose)
                if fwd is not None and fwd.cmd_type == "PATH":
                    next_st = FSMState.REVERSING if fwd.start_cmd == "B" else FSMState.NORMAL
                    self._transition(next_st, "복귀 노드 도착 직후 열린 경로로 출발")
                    self._dispatch(fwd, ts)
                    return StepOutput(prev_state, self.state, fwd, self.graph.get_pose(), snap, "PARK_IMMEDIATE_DEPART")
                return StepOutput(prev_state, self.state, None, pose, snap, "PARKED_AT_PREV_NODE")

            return StepOutput(prev_state, self.state, None, pose, snap, "REVERSING_TO_PARK_NODE")

        if not pose.at_node and not pose.is_reversing:
            self._transition(FSMState.NORMAL, "후진 복귀 완료 및 전진 우회 섹터 진입 -> NORMAL 복귀")
            return self._step_normal(prev_state, pose, snap, map_changed, ts)

        if map_changed and not self.planner.is_node_sequence_traversable(pose, self._active_plan_nodes):
            new_plan = self.planner.plan_reverse_recovery(pose)
            if new_plan.cmd_type == "PATH":
                logger.info("[FSM] REVERSING 중 장애물 변동 -> 우회 대기 없이 경로 즉시 갱신: %s", new_plan.nodes)
                self._dispatch(new_plan, ts)
                return StepOutput(prev_state, self.state, new_plan, self.graph.get_pose(), snap, "REVERSING_REROUTE")

            stop_plan = make_stop_plan()
            self._active_plan_nodes.clear()
            self.ring_buffer.reset_wait_saturation()
            self._transition(FSMState.BLOCKED_WAIT, "REVERSING 중 복귀 경로마저 차단 -> 즉시 정지")
            self._dispatch(stop_plan, ts)
            return StepOutput(prev_state, self.state, stop_plan, pose, snap, "REVERSING_BLOCKED")

        if snap.is_stop_saturated and self.plan_tracker.pending is None:
            self.ring_buffer.reset_wait_saturation()
            return self._replan_from_current(
                prev_state, pose, snap, ts, "REVERSING 중 정지 포화 감지", "REVERSING_STALL_REPLAN"
            )

        return StepOutput(prev_state, self.state, None, pose, snap, "REVERSING_IN_PROGRESS")

    def _sync_plan_progress(self, pose: AGVPose) -> None:
        """
        함수이름: _sync_plan_progress
        기능: 차량이 교차로를 통과하거나 전방 섹터로 진행함에 따라 활성 계획의 잔여 노드 목록을 슬라이싱합니다.
        인자:
            pose (AGVPose): 현재 파이카 위치·방향 스냅샷
        리턴값:
            None: 반환값 없음
        """
        if not self._active_plan_nodes:
            return

        if pose.at_node:
            if (
                pose.curr_node in self._active_plan_nodes
                and self._active_plan_nodes[-1] == self.config.goal_node
            ):
                idx = self._active_plan_nodes.index(pose.curr_node)
                self._active_plan_nodes = self._active_plan_nodes[idx + 1 :]
        else:
            if not pose.is_reversing and pose.next_node in self._active_plan_nodes:
                idx = self._active_plan_nodes.index(pose.next_node)
                self._active_plan_nodes = self._active_plan_nodes[idx:]

    def _transition(self, next_state: FSMState, reason: str) -> None:
        """
        함수이름: _transition
        기능: FSM 상태를 next_state로 전환하고 QA 추적용 상태 전이 로그를 기록합니다.
        인자:
            next_state (FSMState): 전환할 목표 상태
            reason (str): 상태 전환 사유 설명 문자열
        리턴값:
            None: 반환값 없음
        """
        if self.state != next_state:
            logger.info("[FSM] %s -> %s | %s", self.state.value, next_state.value, reason)
            self.state = next_state

    def _dispatch(self, plan: PathPlan, timestamp: float) -> None:
        """
        함수이름: _dispatch
        기능: 확정된 주행 명령 계획을 활성 상태에 저장하고 위치 추적기 및 외부 MQTT 발행 콜백에 전달합니다.
        인자:
            plan (PathPlan): 발행할 경로 또는 정지 계획 객체
            timestamp (float): 발행 기준 UNIX 타임스탬프
        리턴값:
            None: 반환값 없음
        """
        tracker = self.plan_tracker
        if plan.cmd_type == "PATH":
            with tracker.lock:
                # [v0.7] 새 plan_id + 송신 직전 최신 node_seq, 되돌리기용 위치 추적 상태 저장 후 확인 대기 등록
                plan = replace(
                    plan,
                    plan_id=tracker.next_plan_id(),
                    base_node_seq=tracker.latest_node_seq,
                )
                graph_state = self.graph.export_tracking_state()
                self._apply_dispatch_locally(plan)
                tracker.register(plan, graph_state, timestamp)
        else:
            tracker.clear_pending()
            self._apply_dispatch_locally(plan)
        logger.info(
            "[CMD TX] cmd_type=%s plan_id=%s base_node_seq=%s start_cmd=%s nodes=%s commands=%s",
            plan.cmd_type,
            plan.plan_id,
            plan.base_node_seq,
            plan.start_cmd,
            list(plan.nodes),
            list(plan.commands),
        )
        if self._on_dispatch is not None:
            self._on_dispatch(plan, timestamp)

    def _apply_dispatch_locally(self, plan: PathPlan) -> None:
        """
        함수이름: _apply_dispatch_locally
        기능: 송신 계획을 관제 내부 상태(최근 계획, 잔여 노드, 위치 추적기 계획 시퀀스)에 반영합니다.
        인자:
            plan (PathPlan): 송신할 경로 또는 정지 계획 객체
        리턴값:
            None: 반환값 없음
        """
        self.last_dispatched_plan = plan
        self._active_plan_nodes = list(plan.nodes)
        self.graph.notify_command_dispatched(plan.start_cmd, plan.nodes, plan.commands)
