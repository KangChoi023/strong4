# 파이카(AGV) 온보드 주행 · 관제 통신(MQTT v0.7) · 전방 비상정지 통합 폴더 (`pi_car/`)

관제 디바이스와는 **별도의 파이카 탑재 보드(Raspberry Pi 4)**에 이 폴더(`pi_car/`)만 올려 구동합니다.
**두 개의 프로세스**로 나뉘어 동작합니다.
- `live_cam.py` (상시 실행): 전방 카메라 + ONNX 추론(`picar_safety/`) + 웹 화면(8000). 주행을 멈춰도 화면은 계속 나옵니다.
- `car_control_mqtt.py` (주행): 라인트레이싱 + 관제 통신(`control_mqtt/`) + 경로 실행 규칙(`route_exec/`).
  전방 감시 결과는 보드 내부 로컬 소켓(`safety_link.py`)으로 받습니다.

---

## 1. 디렉터리 구조

```text
pi_car/
├── live_cam.py                     # [상시 감시 프로세스] 카메라 + ONNX + 사다리꼴 판정 + 웹 8000, 침입 여부를 주행에 송신
├── car_control_mqtt.py             # [주행 프로세스] car2-volt.py 주행 동작 + route_exec 훅 2곳 + 전방 비상정지
├── car2-volt.py                    # 주행 동작 원본 (조향 감쇠·출발 보정·배터리 전압 비례 출력·로그 파일), 참고용 보관
├── logs/                           # 실행 시 자동 생성: car_control_mqtt_<시각>.log (터미널 출력 + 통신·감시 로그 + 누른 키)
├── safety_link.py                  # 두 프로세스 연결 (로컬 소켓 /tmp/agv_picar_safety.sock, 1초 끊김 시 전진 정지)
├── motor.py / infrared.py / pca9685.py  # Freenove 하드웨어 라이브러리 (배터리 전압은 확장 보드 ADC를 smbus로 직접 읽음)
├── onnx_int8_static_nodecode.onnx  # 1인칭 시점 INT8 정적 양자화 ONNX 가중치 (입력 320x320)
├── requirements.txt                # 파이카 보드 필수 패키지 목록
├── README.md                       # 본 문서
├── control_mqtt/                   # [통신 부품] MQTT 수신·검증·대기칸·경로 리스트 보관, 상태 보고 (규약 v0.7)
│   ├── cmd_receiver.py             #   agv/control/cmd 수신, plan_id 중복 거르기, take_pending/accept/reject/pop_next
│   ├── status_reporter.py          #   agv/car/status 0.5초 주기 + 변화 즉시 보고 (plan_id, last_reject 포함)
│   └── tests/                      #   pytest
├── route_exec/                     # [실행 규칙] 수락·거부(base_node_seq, R1~R4), start_cmd·교차로 행동 실행
│   ├── executor.py
│   └── tests/                      #   pytest
├── picar_safety/                   # [전방 감시] 카메라 + ONNX + 사다리꼴 침입 판정 + SafetyController + 8000포트 웹
│   ├── config.py / roi_zone.py / onnx_detector.py / safety_controller.py
│   ├── display_ui.py / web_streamer.py
│   └── main.py                     #   전방 감시 단독 실행 진입점 (run_safety_pipeline)
└── tests/
    ├── test_picar_safety.py        # B방식 교차 판정, 적치박스 비간섭, 후진 우회, 웹 스트리밍, 주석 컨벤션
    ├── test_car_integration.py     # 주행 모듈 + route_exec + 비상정지·출발 보정 연동 (가짜 모터/센서)
    └── test_safety_link.py         # 프로세스 간 연동: 침입 전달, 끊김 시 정지, 후진 우회, 재접속
```

---

## 1-1. 실행 (두 프로세스)

```bash
cd ~/pi_car
# 1) 상시 전방 감시 (먼저, 계속 켜 둠) -> 브라우저 http://<파이카_IP>:8000
python3 live_cam.py                            # 옵션: --no-web, --port 8001, --threads 2, --conf 0.4, --display

# 2) 주행 (다른 터미널, 필요할 때 껐다 켜기)
python3 car_control_mqtt.py                    # 관제 통신 + 전방 비상정지 (기본 브로커 192.168.20.36:1883)
python3 car_control_mqtt.py --broker 192.168.0.10
python3 car_control_mqtt.py --no-net           # 관제 없이 키보드만 (w/x/a/d/s/q)
python3 car_control_mqtt.py --no-safety        # 전방 비상정지 끄기 (live_cam.py 없이 테스트할 때만)
```

- 주행 동작은 `car2-volt.py`를 따릅니다: 교차로 접근 0.30초, 우회전 0.65초, 회전 전진 보정 125, 조향 감쇠,
  정지 상태 출발 시 0.15초 출발 보정(비상정지 해제 후 재출발 포함), 배터리 전압 비례 출력(기준 7.63V, 정지·교차로 대기 중 측정).
- `live_cam.py`가 꺼져 있거나 멈춰 감시 결과가 **1초 넘게 끊기면 전진이 막힙니다** (후진은 허용, 상태 보고 STOP).
  다시 켜면 자동 재접속 후 이어서 진행합니다.
- 주행 프로세스는 한 번에 하나만 접속됩니다 (두 번 실행하면 두 번째는 거절되어 전진하지 못함).

- **출발은 N1 교차로 위에서** 합니다 (N1 앞 라인에서 출발하면 N1이 첫 교차로로 세어져 행동이 한 칸씩 밀림).
- 메인 루프 순서: 센서 읽기 → 키보드 → `route_exec.tick(car)` → 비상정지 판정 → 상태별 실행.
  교차로 중심에 멈추는 순간(`J_HOLD` 진입) `route_exec.on_junction(car)`이 호출되어 다음 행동을 실행합니다.
- 상태 보고는 `route_exec.report_state(car)`를 사용합니다 (비상정지 중이면 `STOP`).
- **전방 비상정지 적용 범위**: 섹터 전진 주행(`DRIVE`/`STEER`), 교차로 확인·중심 맞추기(`J_VERIFY`/`J_APPROACH`),
  교차로 탈출(`J_EXIT`)에서만 모터를 즉시 정지합니다. 멈춘 동안 해당 동작 타이머도 멈추고, 해제되면 남은 시간만큼 이어서 진행합니다.
  제자리 회전(`J_TURN`/`J_SETTLE`), 후진(`R_*`), 교차로 대기·정지, 후진으로 도착한 교차로의 위치 맞춤 전진에는 적용하지 않습니다.
  후진 상태로 바뀌면 `set_drive_mode("B")`로 전방 정지를 우회하고, 전진 상태로 돌아오면 `"F"`로 감시를 재개합니다.

테스트:

```bash
cd ~/pi_car
python3 -m unittest discover -s tests -v                 # 전방 감시 + 주행 통합 (unittest)
python3 -m pytest -q control_mqtt/tests route_exec/tests  # 통신 부품·실행 규칙 (pytest 필요)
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

## 3. 전방 감시 연동 방식 (프로세스 분리)

`live_cam.py`가 `SafetyController`와 `run_safety_pipeline`을 돌리고, 추론이 끝날 때마다 시각을 기록해
0.05초마다 (디바운싱된 침입 여부, 마지막 추론 시각)을 `safety_link.SafetyLinkServer`로 보냅니다.
주행 측 `safety_link.RemoteSafety`가 `Car.safety`에 연결되어 `should_stop_motor`를 제공합니다:
`(침입 또는 1초 끊김) 이고 후진("B")이 아님`. 구동 방향("F"/"B")은 주행 -> 감시로도 전달되어 웹 화면의 후진 우회 표시에 반영됩니다.
