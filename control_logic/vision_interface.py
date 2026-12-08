"""
모듈이름: vision_interface.py
역할: 라즈베리파이4 파이카메라 및 객체 탐지 추론 모델을 관제 핵심 로직과 느슨하게 결합하기 위한
      표준 입력 데이터 패킷과 스트림 프로토콜을 정의합니다.
주요구성:
    - VisionInferencePacket (데이터클래스): 단일 프레임 영상 및 장애물/파이카 바운딩 박스 전달 패킷
    - VisionSource (프로토콜): 카메라 캡처 + 비전 추론 모듈이 구현해야 할 표준 인터페이스
연동모듈:
    - roi_base.py (BBox 타입 참조)
    - orchestrator.py, main.py (매 프레임 비전 추론 패킷 소비)
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol, Sequence

from .roi_base import BBox


@dataclass
class VisionInferencePacket:
    """
    클래스이름: VisionInferencePacket
    기능: 외부 객체 탐지(비전 추론) 모델이 매 카메라 프레임마다 관제 시스템으로 넘겨주는
          표준 입력 데이터 구조체입니다.
    주요속성:
        frame (Optional[object]): 카메라 원본 OpenCV BGR 배열 (녹화/표시 미사용 시 None 가능)
        obstacle_bboxes (Sequence[BBox]): 장애물(사람, 지게차, 적재물 등)로 분류된 [x1, y1, x2, y2] 목록
        agv_bboxes (Sequence[BBox]): 파이카(AGV)로 분류된 [x1, y1, x2, y2] 목록
        timestamp (Optional[float]): 프레임 캡처 시각 타임스탬프 (None이면 처리 시점 현재 시각 적용)
    """

    frame: Optional[object]
    obstacle_bboxes: Sequence[BBox]
    agv_bboxes: Sequence[BBox]
    timestamp: Optional[float] = None


class VisionSource(Protocol):
    """
    클래스이름: VisionSource
    기능: 실제 Pi Camera + 추론 모델 파이프라인을 관제 메인 루프에 손쉽게 연결하기 위한
          구조적 타이핑 프로토콜(인터페이스) 클래스입니다.
    주요속성:
        없음 (구현체 내부에 카메라 및 추론 모델 세션 보유)
    주요메서드:
        read_inference: 다음 프레임의 추론 패킷(VisionInferencePacket) 반환
    """

    def read_inference(self) -> Optional[VisionInferencePacket]:
        """
        함수이름: read_inference
        기능: 파이카메라 다음 프레임을 캡처하고 추론 모델을 수행한 결과 패킷을 반환합니다.
        인자:
            없음
        리턴값:
            Optional[VisionInferencePacket]: 추론 결과 데이터 패킷 (카메라 스트림 종료 시 None)
        """
