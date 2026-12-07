"""
모듈이름: plan_tracker.py
역할: MQTT 규약 v0.7의 "보내고 확인하는" 계획 관리기입니다. 관제가 보내는 PATH 계획에 plan_id를 매기고,
      파이카 상태 보고(plan_id, last_reject, node_seq)를 보고 계획의 적용·거부·유실을 판정합니다.
      - plan_id: 프로그램 시작 시 int(time.time())에서 시작해 PATH를 보낼 때마다 +1 (재전송도 새 번호)
      - base_node_seq: 계획을 보내기 직전에 받은 최신 상태의 node_seq
      - 적용: 상태의 plan_id가 보낸 번호로 바뀜
      - 거부: last_reject.plan_id가 보낸 번호 (BUSY_JUNCTION_ENTRY는 교차로를 지난 다음 상태까지 대기)
      - 유실: PLAN_ACK_TIMEOUT(2.5초) 안에 적용·거부 어느 쪽도 확인되지 않음
      - 연속 실패 횟수를 세어 PLAN_MAX_FAILURES(3회)에 도달하면 FSM이 STOP을 보냄
      확인 대기 중인 계획은 항상 하나뿐이며, 새 계획을 보내면 대기 대상이 바뀝니다.
      상태 메시지에 plan_id 필드가 한 번도 실려 오지 않은 구버전 파이카(또는 시뮬레이터)에서는 확인을 생략합니다.
주요구성:
    - REJECT_STALE / REJECT_TURN / REJECT_BUSY (상수): 파이카 route_exec 거부 이유 값
    - PendingPlan (데이터클래스): 확인 대기 중인 계획과 송신 직전 위치 추적 상태, 이후 수신 상태 목록
    - PlanEvent (데이터클래스): poll() 판정 결과 (APPLIED / REJECTED / LOST / BUSY_READY)
    - PlanConfirmTracker (클래스): plan_id 발급, 최신 상태 보관, 적용·거부·유실 판정, 연속 실패 계수
연동모듈:
    - state_machine.py (계획 송신 시 register, 매 주기 poll 후 재계산/STOP 결정)
    - orchestrator.py (상태 수신 콜백에서 on_status 호출, lock으로 맵 갱신과 직렬화)
    - mqtt_client.py (CarStatusMessage), path_planner.py (PathPlan)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import logging
import threading
import time
from typing import Dict, List, Optional

from .mqtt_client import CarStatusMessage
from .path_planner import PathPlan

logger = logging.getLogger(__name__)

REJECT_STALE: str = "STALE_BASE_NODE_SEQ"
REJECT_TURN: str = "TURN_OUTSIDE_JUNCTION"
REJECT_BUSY: str = "BUSY_JUNCTION_ENTRY"


@dataclass
class PendingPlan:
    """
    클래스이름: PendingPlan
    기능: 파이카의 적용·거부 확인을 기다리는 계획 1개와 되돌리기용 정보를 담습니다.
    주요속성:
        plan (PathPlan): 송신한 계획 (plan_id, base_node_seq 포함)
        sent_at (float): 송신 시각 (FSM 기준 타임스탬프)
        graph_state (Dict[str, object]): 송신 직전 MapGraph 위치 추적 상태 (거부·유실 시 되돌리기용)
        statuses (List[CarStatusMessage]): 송신 이후 수신한 상태 메시지 (되돌린 뒤 다시 적용)
        busy_wait_seq (Optional[int]): BUSY_JUNCTION_ENTRY 거부 시점의 node_seq (이보다 커지면 재계산)
    """

    plan: PathPlan
    sent_at: float
    graph_state: Dict[str, object]
    statuses: List[CarStatusMessage] = field(default_factory=list)
    busy_wait_seq: Optional[int] = None


@dataclass(frozen=True)
class PlanEvent:
    """
    클래스이름: PlanEvent
    기능: PlanConfirmTracker.poll()이 판정한 계획 확인 결과입니다.
    주요속성:
        kind (str): "APPLIED" | "REJECTED" | "LOST" | "BUSY_READY"
        pending (PendingPlan): 판정 대상이었던 대기 계획
        reason (Optional[str]): 거부 이유 (REJECTED / BUSY_READY일 때)
        failures (int): 이 판정까지 반영한 연속 실패 횟수 (APPLIED면 0)
    """

    kind: str
    pending: PendingPlan
    reason: Optional[str]
    failures: int


class PlanConfirmTracker:
    """
    클래스이름: PlanConfirmTracker
    기능: v0.7 계획 번호 발급과 적용·거부·유실 판정을 담당합니다. 상태 수신(MQTT 스레드)과
          FSM 판단(메인 스레드)이 함께 쓰므로 공개 lock(RLock)으로 보호하며, 오케스트레이터는 같은 lock 안에서
          맵 위치 갱신을 수행해 "되돌리기 + 재적용"과 새 상태 반영이 섞이지 않게 합니다.
    주요속성:
        lock (threading.RLock): 상태 수신·판정·맵 되돌리기 직렬화용 재진입 락
        ack_timeout (float): 유실 판정 시간(초)
        max_failures (int): 연속 실패 STOP 기준 횟수
        confirm_enabled (bool): False면 plan_id 발급만 하고 적용·거부·유실 판정은 하지 않음
        _next_plan_id (int): 다음에 발급할 plan_id
        _pending (Optional[PendingPlan]): 확인 대기 중인 계획
        _failures (int): 연속 실패 횟수 (적용 확인 시 0)
        _latest_node_seq (int): 마지막으로 받은 node_seq (없으면 0)
        _latest_plan_id (Optional[int]): 마지막 상태의 실행 중 계획 번호
        _latest_reject (Optional[Dict[str, object]]): 마지막 상태의 last_reject
        _v07_seen (bool): plan_id 필드가 실린 상태를 한 번이라도 받았는지
    """

    def __init__(
        self,
        ack_timeout: float = 2.5,
        max_failures: int = 3,
        start_plan_id: Optional[int] = None,
        confirm_enabled: bool = True,
    ) -> None:
        """
        함수이름: __init__
        기능: 계획 관리기를 초기화합니다. 시작 번호는 v0.7 C3에 따라 현재 시각(초) 기반입니다.
        인자:
            ack_timeout (float): 유실 판정 시간(초)
            max_failures (int): 연속 실패 STOP 기준 횟수
            start_plan_id (Optional[int]): 시작 plan_id (None이면 int(time.time()))
            confirm_enabled (bool): 적용·거부·유실 판정 사용 여부 (plan_id 발급은 항상 수행)
        리턴값:
            None: 반환값 없음
        """
        self.lock = threading.RLock()
        self.ack_timeout = float(ack_timeout)
        self.max_failures = int(max_failures)
        self.confirm_enabled = bool(confirm_enabled)
        self._next_plan_id = int(time.time()) if start_plan_id is None else int(start_plan_id)
        self._pending: Optional[PendingPlan] = None
        self._failures = 0
        self._latest_node_seq = 0
        self._latest_plan_id: Optional[int] = None
        self._latest_reject: Optional[Dict[str, object]] = None
        self._v07_seen = False

    @property
    def latest_node_seq(self) -> int:
        """
        함수이름: latest_node_seq
        기능: 마지막으로 받은 상태의 node_seq (base_node_seq로 사용)를 반환합니다.
        인자:
            없음
        리턴값:
            int: 최신 node_seq (아직 받은 적 없으면 0)
        """
        with self.lock:
            return self._latest_node_seq

    @property
    def pending(self) -> Optional[PendingPlan]:
        """
        함수이름: pending
        기능: 확인 대기 중인 계획을 반환합니다.
        인자:
            없음
        리턴값:
            Optional[PendingPlan]: 대기 계획, 없으면 None
        """
        with self.lock:
            return self._pending

    @property
    def failures(self) -> int:
        """
        함수이름: failures
        기능: 현재 연속 실패 횟수를 반환합니다.
        인자:
            없음
        리턴값:
            int: 연속 실패 횟수
        """
        with self.lock:
            return self._failures

    def next_plan_id(self) -> int:
        """
        함수이름: next_plan_id
        기능: 새 plan_id를 발급합니다 (발급할 때마다 +1).
        인자:
            없음
        리턴값:
            int: 발급된 plan_id
        """
        with self.lock:
            pid = self._next_plan_id
            self._next_plan_id += 1
            return pid

    def on_status(self, msg: CarStatusMessage) -> None:
        """
        함수이름: on_status
        기능: 파이카 상태 메시지의 node_seq / plan_id / last_reject를 최신값으로 보관하고,
              확인 대기 계획이 있으면 되돌리기 후 재적용할 수 있도록 메시지를 쌓아 둡니다.
        인자:
            msg (CarStatusMessage): 수신한 상태 메시지
        리턴값:
            None: 반환값 없음
        """
        with self.lock:
            if msg.node_seq is not None:
                self._latest_node_seq = int(msg.node_seq)
            if msg.reports_plan:
                self._v07_seen = True
                self._latest_plan_id = msg.plan_id
                self._latest_reject = msg.last_reject
            if self._pending is not None:
                self._pending.statuses.append(msg)

    def register(self, plan: PathPlan, graph_state: Dict[str, object], now: float) -> None:
        """
        함수이름: register
        기능: 방금 보낸 PATH 계획을 확인 대기 대상으로 등록합니다 (이전 대기 계획은 대체).
        인자:
            plan (PathPlan): plan_id와 base_node_seq가 채워진 송신 계획
            graph_state (Dict[str, object]): 송신 직전 MapGraph.export_tracking_state() 결과
            now (float): 송신 시각
        리턴값:
            None: 반환값 없음
        """
        with self.lock:
            self._pending = PendingPlan(plan=plan, sent_at=float(now), graph_state=graph_state)

    def clear_pending(self) -> None:
        """
        함수이름: clear_pending
        기능: 확인 대기 계획을 버립니다 (STOP 송신, 목적지 도착 등 더 확인할 필요가 없을 때).
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        with self.lock:
            self._pending = None

    def reset_failures(self) -> None:
        """
        함수이름: reset_failures
        기능: 연속 실패 횟수를 0으로 되돌립니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        with self.lock:
            self._failures = 0

    def poll(self, now: float) -> Optional[PlanEvent]:
        """
        함수이름: poll
        기능: 확인 대기 계획의 적용·거부·유실을 판정합니다. 판정이 나면 대기 계획을 비우고 결과를 반환합니다.
              BUSY_JUNCTION_ENTRY 거부는 거부 시점 node_seq보다 큰 상태(교차로 통과)를 받을 때까지 기다렸다가
              BUSY_READY로 반환하며, 기다리는 동안에는 유실 타이머를 적용하지 않습니다.
        인자:
            now (float): 현재 시각 (register와 같은 기준)
        리턴값:
            Optional[PlanEvent]: 판정 결과, 아직 판정할 것이 없으면 None
        """
        with self.lock:
            pend = self._pending
            if pend is None or not self._v07_seen or not self.confirm_enabled:
                return None
            pid = pend.plan.plan_id

            if self._latest_plan_id == pid:
                self._pending = None
                self._failures = 0
                return PlanEvent("APPLIED", pend, None, 0)

            rej = self._latest_reject
            if rej is not None and rej.get("plan_id") == pid:
                reason = str(rej.get("reason"))
                if reason == REJECT_BUSY:
                    if pend.busy_wait_seq is None:
                        pend.busy_wait_seq = self._latest_node_seq
                        logger.warning(
                            "[PLAN] plan_id=%s 거부(%s) -> 교차로 통과(node_seq>%d) 후 재계산 대기",
                            pid, reason, pend.busy_wait_seq,
                        )
                        return None
                    if self._latest_node_seq > pend.busy_wait_seq:
                        self._pending = None
                        self._failures += 1
                        return PlanEvent("BUSY_READY", pend, reason, self._failures)
                    return None
                self._pending = None
                self._failures += 1
                return PlanEvent("REJECTED", pend, reason, self._failures)

            if pend.busy_wait_seq is None and now - pend.sent_at >= self.ack_timeout:
                self._pending = None
                self._failures += 1
                return PlanEvent("LOST", pend, None, self._failures)
            return None
