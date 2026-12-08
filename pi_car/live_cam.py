"""
모듈이름: live_cam.py
역할: 파이카 보드에서 상시 실행하는 전방 감시 프로세스입니다. 전방 파이카메라 + ONNX 추론 + 사다리꼴 침입 판정을 돌려
      8000번 포트 웹 화면(탐지 박스, 감시 영역 초록/빨강, STOP 배너, FPS)을 계속 송출하고,
      주행 프로세스(car_control_mqtt.py)가 접속하면 디바운싱된 침입 여부를 로컬 소켓(safety_link.py)으로 보냅니다.
      주행을 멈추거나 재시작해도 카메라와 웹 화면은 끊기지 않습니다.
      이 프로세스가 꺼지거나 멈추면 주행 측은 1초 뒤부터 전진을 막습니다 (안전 우선).
주요구성:
    - PUBLISH_INTERVAL (상수): 주행 프로세스로 상태를 보내는 주기(초)
    - parse_args / build_config: 명령행 옵션 -> PiCarSafetyConfig
    - start_publisher: SafetyController 최신 상태를 주기적으로 송신하는 스레드
    - main: SafetyController 생성 -> 로컬 소켓 서버 -> picar_safety 파이프라인 실행 (Ctrl+C 종료)
연동모듈:
    - picar_safety (PiCarSafetyConfig, SafetyController, TrapezoidSafetyROI, run_safety_pipeline)
    - safety_link.py (SafetyLinkServer)

실행 (pi_car 폴더에서, 주행보다 먼저):
    python3 live_cam.py                 # 상시 전방 감시 + 웹 http://<파이카_IP>:8000
    python3 car_control_mqtt.py         # 주행 (언제든 껐다 켜도 됨)
"""

import argparse
import logging
import threading
import time

from picar_safety import PiCarSafetyConfig, SafetyController, TrapezoidSafetyROI
from picar_safety.main import run_safety_pipeline
from safety_link import SafetyLinkServer

PUBLISH_INTERVAL = 0.05

log = logging.getLogger("live_cam")


def parse_args(argv=None):
    """
    함수이름: parse_args
    기능: 명령행 옵션을 읽습니다.
    인자:
        argv (list | None): 옵션 목록 (None이면 sys.argv)
    리턴값:
        argparse.Namespace: 옵션 값
    """
    parser = argparse.ArgumentParser(description="파이카 상시 전방 감시 (카메라 + ONNX + 웹 8000)")
    parser.add_argument("--source", default=None, help="테스트용 카메라 번호/영상 경로 (기본 Picamera2)")
    parser.add_argument("--conf", type=float, default=None, help="ONNX 신뢰도 임계값")
    parser.add_argument("--threads", type=int, default=None, help="ONNX CPU 스레드 수")
    parser.add_argument("--port", type=int, default=None, help="웹 스트리밍 포트 (기본 8000)")
    parser.add_argument("--no-web", action="store_true", help="웹 스트리밍 끄기")
    parser.add_argument("--display", action="store_true", help="로컬 모니터 창 띄우기")
    return parser.parse_args(argv)


def build_config(args):
    """
    함수이름: build_config
    기능: 명령행 옵션을 picar_safety 설정에 반영합니다.
    인자:
        args (argparse.Namespace): parse_args() 결과
    리턴값:
        PiCarSafetyConfig: 전방 감시 설정
    """
    cfg = PiCarSafetyConfig()
    if args.source is not None:
        cfg.camera_backend = "OPENCV"
        cfg.camera_index = int(args.source) if str(args.source).isdigit() else str(args.source)
    if args.conf is not None:
        cfg.onnx_conf_threshold = float(args.conf)
    if args.threads is not None:
        cfg.onnx_intra_threads = int(args.threads)
    if args.port is not None:
        cfg.web_stream_port = int(args.port)
    if args.no_web:
        cfg.web_stream_enabled = False
    if args.display:
        cfg.display_enabled = True
    cfg.validate()
    return cfg


def start_publisher(controller, server, stop_event):
    """
    함수이름: start_publisher
    기능: 추론이 끝날 때마다 시각을 기록하도록 controller.update를 감싸고, PUBLISH_INTERVAL마다
          (디바운싱 침입 여부, 마지막 추론 시각)을 주행 프로세스로 보내는 데몬 스레드를 시작합니다.
          카메라·추론이 멈추면 시각이 갱신되지 않아 주행 측에서 끊김으로 판정됩니다.
    인자:
        controller (SafetyController): 전방 감시 제어기
        server (SafetyLinkServer): 로컬 소켓 서버
        stop_event (threading.Event): 종료 신호
    리턴값:
        threading.Thread: 시작된 송신 스레드
    """
    last_update = {"ts": None}
    original_update = controller.update

    def timed_update(*args, **kwargs):
        """
        함수이름: timed_update
        기능: 원래 update를 호출한 뒤 마지막 추론 시각을 기록합니다.
        인자:
            *args, **kwargs: SafetyController.update 인자 그대로
        리턴값:
            SafetyStatus: 원래 update 결과
        """
        result = original_update(*args, **kwargs)
        last_update["ts"] = time.time()
        return result

    controller.update = timed_update

    def loop():
        """
        함수이름: loop
        기능: 종료 전까지 주기적으로 상태를 송신합니다 (스레드 본체).
        인자: 없음
        리턴값:
            None: 반환값 없음
        """
        while not stop_event.is_set():
            server.publish(controller.latest_status.debounced_intrusion, last_update["ts"])
            stop_event.wait(PUBLISH_INTERVAL)

    thread = threading.Thread(target=loop, name="safety-publisher", daemon=True)
    thread.start()
    return thread


def main(argv=None):
    """
    함수이름: main
    기능: 전방 감시 서비스를 시작합니다. 파이프라인이 끝나거나 Ctrl+C면 소켓을 닫고 종료합니다.
    인자:
        argv (list | None): 명령행 옵션
    리턴값:
        None: 반환값 없음
    """
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")
    cfg = build_config(parse_args(argv))
    controller = SafetyController(config=cfg, roi=TrapezoidSafetyROI(cfg))
    server = SafetyLinkServer(on_drive_mode=controller.set_drive_mode)
    server.start()
    stop_event = threading.Event()
    start_publisher(controller, server, stop_event)
    try:
        run_safety_pipeline(config=cfg, controller=controller)
    except KeyboardInterrupt:
        log.info("[LIVE-CAM] 종료")
    finally:
        stop_event.set()
        server.stop()


if __name__ == "__main__":
    main()
