# 물류센터 자율주행 로봇(AGV) 관제 시스템

> 현대 AI Campus · 온디바이스 AI 프로젝트 · 4조

`On-Device AI` `Raspberry Pi 4` `YOLO` `INT8 Quantization` `MQTT`

천장 카메라가 내려다보는 3×4 그리드 물류센터 맵에서, 관제 보드가 장애물을 피해 경로를 계산하면 파이카(AGV)가 라인트레이싱으로 그 경로를 따라갑니다. 라즈베리파이 4 두 대에서 **CPU만으로** 객체 탐지를 돌리고, 보드끼리는 MQTT로만 통신합니다.

## 주요 기능

| 기능 | 설명 |
| --- | --- |
| 🗺️ **장애물 인식 · 우회** | 천장 카메라로 경로 위 장애물을 찾아 막힌 칸을 표시하고, BFS로 경로를 다시 계산합니다. 길이 없으면 대기하거나 직전 교차로까지 후진합니다. |
| 🚗 **라인트레이싱 주행** | 적외선 센서 3개로 라인을 따라가고, 교차로마다 관제가 보낸 행동(직진·좌·우·후진·정지)을 실행합니다. |
| 🛑 **전방 비상정지** | 파이카 전방 카메라의 감시 영역에 사람·박스·지게차가 들어오면 정지하고 부저를 울립니다. 감시가 1초 넘게 끊겨도 전진을 막습니다. |
| 📡 **명령 확인 · 재전송** | 계획마다 `plan_id`를 붙여 적용 여부를 확인하고, 유실되면 다시 보내고, 3번 연속 실패하면 정지시킵니다. |
| 🖥️ **웹 모니터링** | 두 보드 모두 `http://<보드_IP>:8000`에서 탐지 결과와 경로가 겹쳐진 실시간 영상을 볼 수 있습니다. |

## 시스템 구성

```mermaid
flowchart LR
    subgraph CTRL[관제 보드 · control_logic]
        CCAM[천장 카메라] --> CLIVE[live_cam.py<br/>ONNX 추론]
        CLIVE --> CMAIN[main.py<br/>맵 · 경로 · FSM]
        BROKER[(Mosquitto)]
        CMAIN <--> BROKER
    end

    subgraph CAR[파이카 · pi_car]
        PCAM[전방 카메라] --> PLIVE[live_cam.py<br/>ONNX 추론]
        PLIVE --> PCAR[car.py<br/>주행 · 비상정지]
        PCAR --> HW[모터 · 센서 · 부저]
    end

    BROKER -- "agv/control/cmd" --> PCAR
    PCAR -- "agv/car/status" --> BROKER
```

| 구분 | 구성 |
| --- | --- |
| Edge Device | Raspberry Pi 4 × 2 (관제 보드 1, 파이카 1) |
| Vehicle | Freenove 4WD Smart Car, 적외선 라인 센서 3개, 부저 |
| Camera | Pi Camera Module × 2 (천장 탑뷰 / 파이카 전방) |
| Detection | YOLO26n → ONNX INT8 (천장 256×256, 전방 320×320), ONNX Runtime CPU |
| Communication | MQTT (Mosquitto), QoS 1 |

## 프로젝트 구조

```
📦 strong4
├── 📂 control_logic   # 관제 보드에 이 폴더만 올려서 실행
├── 📂 pi_car          # 파이카에 이 폴더만 올려서 실행 (메인: car.py)
├── 📂 model_training  # 모델 학습 · 양자화 노트북, 데이터 전처리 도구
├── 📂 vision          # 모델 가중치 · 양자화 비교 · 검증 도구
├── 📂 docs            # 관제 로직 명세서, MQTT 통신 규약
└── 📂 archive         # 이전 차량 코드
```

## 실행 방법

```bash
# 관제 보드 (Mosquitto 설치 후)
cd ~/control_logic
python live_cam.py      # 1) 천장 카메라 + 추론 + 웹
python main.py          # 2) 관제 로직

# 파이카
cd ~/pi_car
python3 live_cam.py &   # 1) 전방 감시 + 웹
python3 car.py          # 2) 주행 (--no-net: 키보드만, --no-safety: 비상정지 끄기)
```

설치 방법과 옵션은 [control_logic/README.md](control_logic/README.md), [pi_car/README.md](pi_car/README.md)에 있습니다. 출발은 **N1 교차로 위에서** 합니다.

## 모델 양자화

Pi 4 CPU에서 실시간으로 돌리기 위해 YOLO nano 모델을 INT8로 양자화했습니다. 모델 전체를 단순 min-max로 정적 양자화하면 mAP가 0으로 떨어져서, 박스 디코딩 부분을 양자화에서 빼는 `nodecode` 방식을 씁니다.

| 모델 (3인칭, 입력 320) | 방식 | 용량(MB) | mAP50 | 추론(ms) |
| --- | --- | --- | --- | --- |
| v8n | PyTorch | 6.5 | 0.974 | 47.0 |
| v8n | INT8 nodecode | 3.5 | 0.974 | 25.5 |
| v11n | INT8 nodecode | 3.1 | 0.972 | 23.8 |
| v26n | INT8 nodecode | 3.0 | 0.975 | 25.5 |

최종 모델은 YOLO26n INT8 nodecode입니다 (천장 입력 256, 전방 입력 320 + Percentile 보정). 전체 비교는 `vision/third_person/320/*/비교표.csv`, 학습·양자화 과정은 [model_training/README.md](model_training/README.md)에 있습니다.

## 문서

| 문서 | 내용 |
| --- | --- |
| [docs/agv_control_logic_spec.html](docs/agv_control_logic_spec.html) | 관제 로직 명세: 맵, 비전 연동, 위치 추적, 경로 탐색, 상태 머신 |
| [docs/mqtt_protocol_v0.7.html](docs/mqtt_protocol_v0.7.html) | MQTT 통신 규약: 메시지 형식, 수락·거부 규칙 |
