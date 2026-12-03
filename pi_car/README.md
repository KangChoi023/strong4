# 파이카(AGV) 온보드 전방 추론 · 정지 판정 · 실시간 디스플레이 모듈 (`PI car/`)

관제 디바이스와는 **별도의 파이카 탑재 보드(Raspberry Pi)**로 이 폴더(`PI car/`)만 단독 이식하여 구동하는 **1인칭 전방 안전 감시 패키지(`picar_safety/`)**입니다.

---

## 1. 디렉터리 구조

```text
PI car/
├── onnx_int8_static_nodecode.onnx  # 1인칭 시점 INT8 정적 양자화 ONNX 가중치 (입력 320x320)
├── requirements.txt                # 파이카 보드 필수 패키지 목록
├── README.md                       # 단독 실행 및 타 팀원(모터·MQTT) 통합 가이드
├── picar_safety/
│   ├── __init__.py                 # 외부 통합용 공개 클래스 노출
│   ├── config.py                   # 640x480 해상도, 사다리꼴 ROI 비율, B방식 판정, 디바운싱 설정
│   ├── roi_zone.py                 # 차체 폭 여유 사다리꼴 ROI 생성 및 B방식(전체 BBox 교차) 판정기
│   ├── onnx_detector.py            # Picamera2(OpenCV 폴백) 캡처 및 1인칭 ONNX 추론 모듈
│   ├── safety_controller.py        # 침입 디바운싱, STOP/MOVING 일원화 상태 관리 및 후진('B') 우회 제어기
│   ├── display_ui.py               # 실시간 오버레이 합성 (안전: 초록 / 침입: 빨강+경고배너 / FPS 표시) 및 웹 송출
│   ├── web_streamer.py             # live_cam.py 호환 8000번 포트 다중 접속 MJPEG 라이브 웹 서버
│   └── main.py                     # 4단계 전방 감시 단독 실행 진입점
└── tests/
    └── test_picar_safety.py        # B방식 교차 판정, 적치박스 비간섭, 후진 우회, 웹 스트리밍, 주석 컨벤션 테스트
```

---

## 2. 파이카 보드 단독 실행 및 웹 브라우저 접속 방법

별도 모니터(HDMI)를 연결하지 않아도 실행 즉시 기존 `live_cam.py`와 동일한 **8000번 포트 웹 서버**가 백그라운드로 열립니다. 단독 테스트와 실제 무선 주행 시연 중 언제든 같은 공유기(Wi-Fi)의 노트북·스마트폰 브라우저에서 접속해 오버레이 화면을 실시간으로 볼 수 있습니다.

```bash
# 1) PI car 폴더 안에서 패키지 설치 (Picamera2 사용 시 --system-site-packages 권장)
pip install -r requirements.txt

# 2) 파이카메라 + ONNX 추론 + 8000번 포트 웹 라이브 스트리밍 즉시 시작
python -m picar_safety.main

# -> 브라우저에서 접속: http://<파이카_IP>:8000  (상태 JSON 확인: http://<파이카_IP>:8000/status)

# (선택) 로컬 HDMI 모니터 창(cv2.imshow)도 동시에 띄우고 싶을 때
python -m picar_safety.main --display

# (선택) 웹 포트를 변경하거나 저장된 영상 파일로 테스트할 때
python -m picar_safety.main --port 8080 --source sample_drive.mp4
```

---

## 3. 타 팀원 모듈(모터 구동 · MQTT 통신 파서) 합치기 가이드

추후 모터/통신 담당 팀원의 코드가 준비되면 `SafetyController` 하나를 공유하여 바로 연결할 수 있습니다.

1. **통합 상태명 일원화 (`"STOP"` / `"MOVING"`)**:
   - 별도의 `EMERGENCY_STOP` 구분 없이 명세에 맞춰 `controller.reported_car_state`가 `"STOP"` 또는 `"MOVING"`을 반환합니다.
   - 관제 디바이스는 파이카가 보내는 `"STOP"` 신호가 링버퍼 크기만큼 포화되었는지 여부로 **교차로 일시 정지**와 **전방 장애물 정지**를 자동 구분합니다.
2. **후진(`"B"`) 탈출 시 데드락 자동 방지**:
   - 전방 장애물로 멈춘 뒤 관제에서 `start_cmd: "B"`(후진) 명령을 수신했을 때 통신 파서가 `controller.set_drive_mode("B")`를 호출해주면, 전방 카메라에 장애물이 여전히 잡혀 있어도 정지 락이 우회되어 자연스럽게 직전 교차로로 후진 복귀할 수 있습니다.

```python
import threading
from picar_safety import PiCarSafetyConfig, SafetyController, SafetyStatus
from picar_safety.main import run_safety_pipeline


def handle_obstacle_stop(status: SafetyStatus) -> None:
    # 모터 팀원 함수 연결: 즉시 바퀴 정지!
    # motor_driver.stop_immediately()
    print(f"[MOTOR] 전방 장애물 감지 -> 즉시 정지! ({len(status.intruding_objects)}개)")


def handle_obstacle_clear(status: SafetyStatus) -> None:
    # 모터 팀원 함수 연결: 주행 재개 허용!
    # motor_driver.resume_line_tracing()
    print("[MOTOR] 전방 클리어 -> 주행 재개 허용!")


cfg = PiCarSafetyConfig()  # 640x480, DISPLAY_ENABLED=True
safety_ctrl = SafetyController(cfg, on_stop=handle_obstacle_stop, on_clear=handle_obstacle_clear)

# 1) 카메라 + ONNX 추론 + 실시간 디스플레이는 백그라운드(또는 메인) 스레드에서 구동
vision_thread = threading.Thread(
    target=run_safety_pipeline,
    kwargs={"config": cfg, "controller": safety_ctrl},
    daemon=True,
)
vision_thread.start()

# 2) 통신 파서 팀원 모듈에서 명령 실행 시 구동 방향 알려주기 (후진 'B' 데드락 방지)
# safety_ctrl.set_drive_mode(cmd)   # cmd가 "B"이면 후진 우회, "S"/"L"/"R"이면 전진 감시 활성화

# 3) MQTT 상태 송신 팀원 모듈에서 주기적으로 상태 읽어가기 ("STOP" | "MOVING")
# current_state = safety_ctrl.reported_car_state
```
