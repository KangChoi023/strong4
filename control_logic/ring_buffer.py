"""
모듈이름: ring_buffer.py
역할: 고정 크기(RING_BUFFER_SIZE) 링버퍼를 이용해 파이카의 정지 포화(STOP_SATURATED),
      통신 두절(DISCONNECTED), 통신 복원(RECONNECTED) 상태를 스레드 안전하게 판별합니다.
주요구성:
    - RingBufferSnapshot (데이터클래스): 특정 시점의 링버퍼 배열 및 판정 결과 불변 스냅샷
    - StatusRingBuffer (클래스): COMM_TIMEOUT 기반 상태 기록 및 포화/두절/복원 감시기
연동모듈:
    - mqtt_client.py / main.py (파이카 상태 수신 시 record_rx 호출)
    - state_machine.py (주기적 tick 호출 및 대기 진입 시 reset_wait_saturation 호출)
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import threading
import time
from typing import Deque, Optional, Tuple

# ============================================================================
# [상수구역] 파이카 수신 상태값 및 링버퍼 내부 기록 항목 정의
# - VALID_CAR_STATES: 파이카가 MQTT로 송신할 수 있는 유효 주행 상태 ("MOVING" | "STOP")
# - BUFFER_ENTRIES: 링버퍼 슬롯에 저장되는 3종 상태 ("MOVING" | "STOP" | "NONE")
# ============================================================================
VALID_CAR_STATES = ("MOVING", "STOP")
BUFFER_ENTRIES = ("MOVING", "STOP", "NONE")


@dataclass(frozen=True)
class RingBufferSnapshot:
    """
    클래스이름: RingBufferSnapshot
    기능: 특정 폴링 또는 조회 시점의 링버퍼 내부 상태와 통신/정지 판정 결과를 담는 불변 데이터클래스입니다.
    주요속성:
        buffer (Tuple[str, ...]): 현재 링버퍼에 저장된 상태 문자열 튜플
        capacity (int): 링버퍼 최대 슬롯 용량
        is_disconnected (bool): 버퍼 전체가 NONE으로 가득 차 통신 두절로 판정되었는지 여부
        reconnected_just_now (bool): DISCONNECTED 상태에서 방금 메시지가 수신되어 복원되었는지 여부
        is_stop_saturated (bool): 버퍼 전체가 STOP으로 가득 차 정지 포화에 도달했는지 여부
        last_rx_state (Optional[str]): 가장 최근 수신된 차량 상태 ("MOVING" | "STOP" | None)
        seconds_since_rx (Optional[float]): 마지막 상태 수신 시각으로부터 경과한 시간(초)
    """

    buffer: Tuple[str, ...]
    capacity: int
    is_disconnected: bool
    reconnected_just_now: bool
    is_stop_saturated: bool
    last_rx_state: Optional[str]
    seconds_since_rx: Optional[float]


class StatusRingBuffer:
    """
    클래스이름: StatusRingBuffer
    기능: 파이카 발행 주기(0.2~0.5초)와 관제 갱신 주기(0.2초) 차이를 COMM_TIMEOUT으로 보정하면서
          고정 크기 링버퍼를 갱신하고 정지 포화 및 통신 끊김/복원을 스레드 안전하게 감지하는 클래스입니다.
    주요속성:
        _size (int): 링버퍼 최대 크기
        _comm_timeout (float): NONE 기록으로 전환하는 통신 타임아웃 시간(초)
        _buffer (Deque[str]): 최근 상태 이력을 보관하는 고정 길이 덱(deque)
        _lock (threading.RLock): MQTT 수신 스레드와 메인 루프 간 동기화 재진입 락
        _last_rx_time / _last_rx_state: 마지막 수신 시각 및 상태값
        _is_disconnected / _pending_reconnected (bool): 통신 두절 상태 및 복원 직후 이벤트 플래그
    주요메서드:
        record_rx: 파이카 MQTT 메시지 수신 기록 및 복원 감지
        tick: 주기적 버퍼 슬롯 기록 및 포화/두절 판정
        reset_wait_saturation: 대기 상태 진입 시 정지 포화 카운트 초기화
        snapshot: 상태 변경 없는 읽기 전용 스냅샷 조회
    """

    def __init__(self, size: int = 4, comm_timeout: float = 1.0) -> None:
        """
        함수이름: __init__
        기능: 고정 크기 상태 감시 링버퍼와 통신 타임아웃, 스레드 동기화 락을 초기화합니다.
        인자:
            size (int): 링버퍼 최대 슬롯 크기 (기본값: 4)
            comm_timeout (float): 수신 타임아웃(NONE 전환) 판정 기준 시간(초) (기본값: 1.0)
        리턴값:
            None: 반환값 없음
        """
        if size < 1:
            raise ValueError("링버퍼 크기는 1 이상이어야 합니다.")
        if comm_timeout <= 0:
            raise ValueError("comm_timeout은 0보다 커야 합니다.")

        self._size: int = size
        self._comm_timeout: float = comm_timeout
        self._buffer: Deque[str] = deque(maxlen=size)
        self._lock = threading.RLock()

        self._last_rx_time: Optional[float] = None
        self._last_rx_state: Optional[str] = None
        self._is_disconnected: bool = False
        self._pending_reconnected: bool = False

    @property
    def size(self) -> int:
        """
        함수이름: size
        기능: 링버퍼의 고정 최대 크기를 반환합니다.
        인자:
            없음
        리턴값:
            int: 링버퍼 슬롯 용량
        """
        return self._size

    @property
    def comm_timeout(self) -> float:
        """
        함수이름: comm_timeout
        기능: 마지막 수신 시각 이후 NONE 기록으로 전환하기까지의 통신 타임아웃(초)을 반환합니다.
        인자:
            없음
        리턴값:
            float: 통신 타임아웃 시간(초)
        """
        return self._comm_timeout

    def record_rx(self, state: str, now: Optional[float] = None) -> bool:
        """
        함수이름: record_rx
        기능: 파이카로부터 MQTT 상태(MOVING | STOP) 수신 시 최신 상태와 수신 시각을 갱신하고,
              기존 통신 두절(DISCONNECTED) 상태였다면 복원(RECONNECTED) 이벤트를 활성화합니다.
        인자:
            state (str): 수신된 차량 주행 상태 문자열 ("MOVING" 또는 "STOP")
            now (Optional[float]): 기준 시각 타임스탬프 (None이면 현재 monotonic 시각 사용)
        리턴값:
            bool: DISCONNECTED 상태에서 방금 통신이 복원되었으면 True, 아니면 False
        """
        normalized = state.strip().upper()
        if normalized not in VALID_CAR_STATES:
            raise ValueError(f"유효하지 않은 차량 상태값: {state}")

        ts = time.monotonic() if now is None else float(now)
        with self._lock:
            reconnected = False
            if self._is_disconnected:
                self._is_disconnected = False
                self._pending_reconnected = True
                self._buffer.clear()
                reconnected = True

            self._last_rx_time = ts
            self._last_rx_state = normalized
            return reconnected

    def tick(self, now: Optional[float] = None) -> RingBufferSnapshot:
        """
        함수이름: tick
        기능: STATUS_POLL_INTERVAL 주기마다 호출되어 COMM_TIMEOUT 초과 여부에 따라
              직전 수신 상태 또는 NONE을 링버퍼에 1칸 기록하고 포화/두절 상태를 판별합니다.
        인자:
            now (Optional[float]): 폴링 기준 시각 타임스탬프 (None이면 현재 monotonic 시각 사용)
        리턴값:
            RingBufferSnapshot: 갱신 직후의 링버퍼 배열 및 통신/정지 포화 판정 결과 스냅샷
        """
        ts = time.monotonic() if now is None else float(now)
        with self._lock:
            if (
                self._last_rx_time is None
                or self._last_rx_state is None
                or (ts - self._last_rx_time) > self._comm_timeout
            ):
                entry = "NONE"
            else:
                entry = self._last_rx_state

            self._buffer.append(entry)

            if len(self._buffer) == self._size and all(x == "NONE" for x in self._buffer):
                self._is_disconnected = True

            reconnected_now = self._pending_reconnected
            self._pending_reconnected = False

            stop_saturated = (
                len(self._buffer) == self._size
                and all(x == "STOP" for x in self._buffer)
            )
            elapsed = None if self._last_rx_time is None else max(0.0, ts - self._last_rx_time)

            return RingBufferSnapshot(
                buffer=tuple(self._buffer),
                capacity=self._size,
                is_disconnected=self._is_disconnected,
                reconnected_just_now=reconnected_now,
                is_stop_saturated=stop_saturated,
                last_rx_state=self._last_rx_state,
                seconds_since_rx=elapsed,
            )

    def reset_wait_saturation(self) -> None:
        """
        함수이름: reset_wait_saturation
        기능: DETOUR_WAIT 또는 BLOCKED_WAIT 상태 진입 시 기존 버퍼에 누적된 STOP 기록을 비워
              새로운 정지 대기 시간을 처음부터 카운트하도록 초기화합니다.
        인자:
            없음
        리턴값:
            None: 반환값 없음
        """
        with self._lock:
            self._buffer.clear()

    def snapshot(self, now: Optional[float] = None) -> RingBufferSnapshot:
        """
        함수이름: snapshot
        기능: 링버퍼에 새로운 항목을 추가하지 않고 현재 시점의 상태 스냅샷만 안전하게 조회합니다.
        인자:
            now (Optional[float]): 경과 시간 계산용 기준 시각 타임스탬프 (None이면 현재 시각)
        리턴값:
            RingBufferSnapshot: 현재 링버퍼 상태 스냅샷 객체
        """
        ts = time.monotonic() if now is None else float(now)
        with self._lock:
            stop_saturated = (
                len(self._buffer) == self._size
                and all(x == "STOP" for x in self._buffer)
            )
            elapsed = None if self._last_rx_time is None else max(0.0, ts - self._last_rx_time)
            return RingBufferSnapshot(
                buffer=tuple(self._buffer),
                capacity=self._size,
                is_disconnected=self._is_disconnected,
                reconnected_just_now=self._pending_reconnected,
                is_stop_saturated=stop_saturated,
                last_rx_state=self._last_rx_state,
                seconds_since_rx=elapsed,
            )
