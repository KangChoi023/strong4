"""
모듈이름: safety_controller.py
역할: 전방 사다리꼴 감시 영역 침입 결과에 연속 프레임 디바운싱과 후진("B") 데드락 방지 우회 로직을 적용하여,
      파이카의 통합 주행 상태("STOP" / "MOVING")를 결정하고 타 팀원 모듈(모터 제어·MQTT 상태 송신)에 전달합니다.
주요구성:
    - SafetyStatus (데이터클래스): 매 프레임 산출되는 정지 여부, 보고용 상태("STOP"/"MOVING"), 침입 객체 스냅샷
    - SafetyController (클래스): 스레드 안전 상태 관리, 디바운싱, 후진 우회, on_stop/on_clear 콜백 호출 제어기
연동모듈:
    - config.py (PiCarSafetyConfig 참조)
    - roi_zone.py (DetectedObject, TrapezoidSafetyROI 참조)
"""

from __future__ import annotations

from dataclasses import dataclass
import logging
import threading
import time
from typing import Callable, Optional, Sequence, Tuple

from .config import PiCarSafetyConfig
from .roi_zone import DetectedObject, TrapezoidSafetyROI

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class SafetyStatus:
    """
    클래스이름: SafetyStatus
    기능: 단일 프레임의 전방 감시 판정 결과와 모터/MQTT 연동 모듈이 참조할 통합 상태("STOP" / "MOVING")를 담는 불변 구조체입니다.
    주요속성:
        car_state (str): MQTT 보고 및 모터 연동용 통합 상태 ("STOP" | "MOVING")
        should_stop_motor (bool): 전방 장애물로 인해 즉시 모터를 정지시켜야 하면 True, 주행 가능하면 False
        raw_intrusion (bool): 이번 단일 프레임에서 사다리꼴 감시 영역 침입이 발생했는지 여부
        debounced_intrusion (bool): 연속 프레임 디바운싱을 거친 확정 침입 상태
        drive_mode (str): 외부 모터/통신 파서에서 알려준 현재 구동 명령 모드 ("F": 전진 | "B": 후진 | "P": 정지)
        reverse_bypassed (bool): 후진("B") 중이어서 전방 장애물 정지 락이 우회되었으면 True
        all_detections (Tuple[DetectedObject, ...]): 이번 프레임에 탐지된 전체 대상 클래스 객체 목록
        intruding_objects (Tuple[DetectedObject, ...]): 사다리꼴 감시 영역 내부로 침입한 객체 목록
        timestamp (float): 판정 시각 UNIX 타임스탬프
    """

    car_state: str
    should_stop_motor: bool
    raw_intrusion: bool
    debounced_intrusion: bool
    drive_mode: str
    reverse_bypassed: bool
    all_detections: Tuple[DetectedObject, ...]
    intruding_objects: Tuple[DetectedObject, ...]
    timestamp: float


class SafetyController:
    """
    클래스이름: SafetyController
    기능: 전방 감시 영역 침입 여부에 진입/해제 디바운싱을 적용하여 파이카 상태("STOP" / "MOVING")를 결정하고,
          상태 전환 시 모터·통신 담당 팀원 모듈의 콜백(on_stop / on_clear)을 스레드 안전하게 호출하는 제어기 클래스입니다.
    주요속성:
        config (PiCarSafetyConfig): 디바운싱 프레임 수 및 후진 우회 설정 객체
        roi (TrapezoidSafetyROI): 전방 사다리꼴 감시 영역 판정기
    주요메서드:
        set_drive_mode: 통신 파싱/모터 모듈로부터 현재 구동 방향("F", "B", "P") 수신
        update: 단일 프레임 탐지 객체 목록 입력 및 최신 SafetyStatus 반환
        should_stop_motor / reported_car_state: 타 스레드(모터/MQTT)에서 즉시 읽을 수 있는 스레드 안전 프로퍼티
    """

    def __init__(
        self,
        config: PiCarSafetyConfig,
        roi: Optional[TrapezoidSafetyROI] = None,
        on_stop: Optional[Callable[[SafetyStatus], None]] = None,
        on_clear: Optional[Callable[[SafetyStatus], None]] = None,
    ) -> None:
        """
        함수이름: __init__
        기능: 전방 안전 제어기와 디바운싱 카운터, 스레드 락, 모터 정지/해제 콜백을 초기화합니다.
        인자:
            config (PiCarSafetyConfig): 디바운싱 및 후진 우회 정책 설정 객체
            roi (Optional[TrapezoidSafetyROI]): 외부 주입 사다리꼴 ROI 판정기 (None이면 자동 생성)
            on_stop (Optional[Callable[[SafetyStatus], None]]): "STOP" 전환 직후 1회 호출될 콜백 함수
            on_clear (Optional[Callable[[SafetyStatus], None]]): 장애물 해소로 "MOVING" 복귀 직후 1회 호출될 콜백 함수
        리턴값:
            None: 반환값 없음
        """
        self.config = config
        self.roi = roi or TrapezoidSafetyROI(config)
        self._on_stop = on_stop
        self._on_clear = on_clear

        self._lock = threading.Lock()
        self._drive_mode: str = "F"
        self._debounced_intrusion: bool = False
        self._on_streak: int = 0
        self._off_streak: int = 0
        self._motor_stopped_by_safety: bool = False
        self._latest_status: SafetyStatus = SafetyStatus(
            car_state="MOVING",
            should_stop_motor=False,
            raw_intrusion=False,
            debounced_intrusion=False,
            drive_mode="F",
            reverse_bypassed=False,
            all_detections=(),
            intruding_objects=(),
            timestamp=time.time(),
        )

    @property
    def should_stop_motor(self) -> bool:
        """
        함수이름: should_stop_motor
        기능: 모터 제어 스레드에서 현재 전방 장애물 정지 상태인지 즉시 조회하는 스레드 안전 프로퍼티입니다.
        인자:
            없음
        리턴값:
            bool: 전방 장애물로 인해 모터를 멈춰야 하면 True, 아니면 False
        """
        with self._lock:
            return self._motor_stopped_by_safety

    @property
    def reported_car_state(self) -> str:
        """
        함수이름: reported_car_state
        기능: MQTT 상태 보고 모듈(`agv/car/status`)이 참조할 통합 상태 문자열("STOP" 또는 "MOVING")을 반환합니다.
              (별도 EMERGENCY_STOP 구분 없이 관제 링버퍼 규격에 맞춰 "STOP" / "MOVING"으로 일원화합니다.)
        인자:
            없음
        리턴값:
            str: "STOP" 또는 "MOVING"
        """
        with self._lock:
            return self._latest_status.car_state

    @property
    def latest_status(self) -> SafetyStatus:
        """
        함수이름: latest_status
        기능: 가장 최근 프레임에서 평가된 전체 SafetyStatus 스냅샷을 스레드 안전하게 반환합니다.
        인자:
            없음
        리턴값:
            SafetyStatus: 최신 안전 감시 상태 스냅샷
        """
        with self._lock:
            return self._latest_status

    def set_drive_mode(self, mode: str) -> None:
        """
        함수이름: set_drive_mode
        기능: 통신 파싱/모터 모듈에서 현재 수행 중인 명령 모드("F": 전진/회전, "B": 직선 후진, "P": 정지)를 알려줍니다.
              "B"(후진) 전환 시 전방에 장애물이 남아 있어도 모터가 후진으로 빠져나갈 수 있도록 정지 락을 즉시 해제합니다.
        인자:
            mode (str): 현재 구동 모드 ("F" | "S" | "L" | "R" -> 전진계열 "F", "B" -> 후진 "B", "P" -> 정지 "P")
        리턴값:
            None: 반환값 없음
        """
        normalized = mode.strip().upper()
        if normalized in ("S", "L", "R", "F", "MOVING"):
            mapped = "F"
        elif normalized == "B":
            mapped = "B"
        else:
            mapped = "P"

        fire_clear_cb: Optional[SafetyStatus] = None
        with self._lock:
            self._drive_mode = mapped
            if (
                mapped == "B"
                and self.config.bypass_stop_when_reversing
                and self._motor_stopped_by_safety
            ):
                self._motor_stopped_by_safety = False
                self._latest_status = SafetyStatus(
                    car_state="MOVING",
                    should_stop_motor=False,
                    raw_intrusion=self._latest_status.raw_intrusion,
                    debounced_intrusion=self._debounced_intrusion,
                    drive_mode=self._drive_mode,
                    reverse_bypassed=True,
                    all_detections=self._latest_status.all_detections,
                    intruding_objects=self._latest_status.intruding_objects,
                    timestamp=time.time(),
                )
                fire_clear_cb = self._latest_status
                logger.info("[PICAR-SAFETY] 후진('B') 명령 진입 -> 전방 장애물 정지 락 우회(탈출 허용)")

        if fire_clear_cb is not None and self._on_clear is not None:
            self._on_clear(fire_clear_cb)

    def update(
        self,
        detections: Sequence[DetectedObject],
        timestamp: Optional[float] = None,
    ) -> SafetyStatus:
        """
        함수이름: update
        기능: 단일 프레임의 탐지 객체들에 대해 사다리꼴 침입 여부(B방식)와 연속 프레임 디바운싱을 수행하여
              "STOP" / "MOVING" 상태를 갱신하고 전환 발생 시 콜백을 호출합니다.
        인자:
            detections (Sequence[DetectedObject]): ONNX 추론기에서 반환된 대상 객체 목록
            timestamp (Optional[float]): 프레임 시각 타임스탬프 (None이면 현재 시각)
        리턴값:
            SafetyStatus: 갱신된 최신 안전 판정 스냅샷
        """
        ts = time.time() if timestamp is None else float(timestamp)
        tagged_all, intruded = self.roi.evaluate_detections(detections)
        raw_hit = len(intruded) > 0

        cb_to_call: Optional[Callable[[SafetyStatus], None]] = None

        with self._lock:
            if raw_hit:
                self._on_streak += 1
                self._off_streak = 0
                if (
                    not self._debounced_intrusion
                    and self._on_streak >= self.config.intrusion_on_frames
                ):
                    self._debounced_intrusion = True
            else:
                self._off_streak += 1
                self._on_streak = 0
                if (
                    self._debounced_intrusion
                    and self._off_streak >= self.config.intrusion_off_frames
                ):
                    self._debounced_intrusion = False

            reverse_bypassed = (
                self._debounced_intrusion
                and self._drive_mode == "B"
                and self.config.bypass_stop_when_reversing
            )
            next_stop = self._debounced_intrusion and not reverse_bypassed

            if self._drive_mode == "P":
                car_state = "STOP"
            elif next_stop:
                car_state = "STOP"
            else:
                car_state = "MOVING"

            prev_stop = self._motor_stopped_by_safety
            self._motor_stopped_by_safety = next_stop

            status = SafetyStatus(
                car_state=car_state,
                should_stop_motor=next_stop,
                raw_intrusion=raw_hit,
                debounced_intrusion=self._debounced_intrusion,
                drive_mode=self._drive_mode,
                reverse_bypassed=reverse_bypassed,
                all_detections=tuple(tagged_all),
                intruding_objects=tuple(intruded),
                timestamp=ts,
            )
            self._latest_status = status

            if not prev_stop and next_stop:
                cls_summary = [f"{o.class_name}({o.confidence:.2f})" for o in intruded]
                logger.warning("[PICAR-SAFETY] 전방 침입 정지(STOP) 발동! 감지 객체=%s", cls_summary)
                cb_to_call = self._on_stop
            elif prev_stop and not next_stop:
                logger.info("[PICAR-SAFETY] 전방 감시 영역 클리어 -> 주행 재개(MOVING) 허용")
                cb_to_call = self._on_clear

        if cb_to_call is not None:
            cb_to_call(status)

        return status
