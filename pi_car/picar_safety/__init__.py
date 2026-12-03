"""
모듈이름: __init__.py
역할: 파이카(AGV) 온보드 1인칭 전방 감시·정지 판단·인터페이스 디스플레이 패키지(picar_safety) 초기화 및
      타 팀원(모터 제어·MQTT 통신) 연동용 핵심 클래스를 공개합니다.
주요구성:
    - PiCarSafetyConfig: 파이카 전방 감시 및 디스플레이 설정 데이터클래스
    - DetectedObject / TrapezoidSafetyROI: 탐지 객체 데이터 및 사다리꼴 감시 영역 판정기
    - SafetyStatus / SafetyController: 통합 상태("STOP"/"MOVING") 제어 및 모터/통신 연동 인터페이스
    - PiCarONNXDetector / PiCarCameraGrabber: 파이카메라 캡처 및 1인칭 ONNX 추론기
    - PiCarDisplayUI: 실시간 OpenCV 인터페이스 디스플레이 및 내장 웹 송출기
    - PiCarWebStreamer: 8000번 포트 MJPEG 라이브 웹 스트리밍 서버
연동모듈:
    - config.py, roi_zone.py, onnx_detector.py, safety_controller.py, display_ui.py, web_streamer.py
"""

from .config import PiCarSafetyConfig
from .display_ui import PiCarDisplayUI
from .onnx_detector import PiCarCameraGrabber, PiCarONNXDetector
from .roi_zone import DetectedObject, TrapezoidSafetyROI
from .safety_controller import SafetyController, SafetyStatus
from .web_streamer import PiCarWebStreamer

__all__ = [
    "PiCarSafetyConfig",
    "DetectedObject",
    "TrapezoidSafetyROI",
    "SafetyStatus",
    "SafetyController",
    "PiCarCameraGrabber",
    "PiCarONNXDetector",
    "PiCarDisplayUI",
    "PiCarWebStreamer",
]
