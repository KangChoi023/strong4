# 물류센터 자율주행 로봇(AGV) 관제 디바이스 핵심 제어 로직

온디바이스 환경(**Raspberry Pi 4, CPU Only**)에서 동작하는 3×4 그리드 물류센터 피킹장 자율주행 관제 시스템의 **관제 디바이스 핵심 제어 패키지(`control_logic/`)**입니다.  
전체 시스템 명세는 [`agv_control_logic_spec.html`](./agv_control_logic_spec.html)을 참고하세요.

---

## 1. 디렉터리 및 모듈 구성 (`control_logic/` 단독 이식형)

이 `control_logic/` 폴더 하나만 관제 디바이스(Raspberry Pi 4)에 그대로 업로드하면 모든 가중치, 코드, 설정, 테스트가 자급자족으로 동작합니다.

```text
control_logic/
├── onnx_int8_dynamic.onnx         # 관제 탑뷰 INT8 동적 양자화 ONNX 가중치 (입력 320x320, 5클래스)
├── requirements.txt               # 관제 디바이스(Raspberry Pi 4) 필수 패키지 목록
├── README.md                      # 관제 보드 설치·실행 및 코딩 컨벤션 가이드
├── agv_control_logic_spec.html    # 전체 시스템 아키텍처, 프로토콜, FSM 명세서
├── POTENTIAL_ISSUES_AND_NOTES.md  # 정팔각형 경계 판정, 파이카 미학습 추론, 링버퍼 튜닝 시 잠재 이슈 정리 문서
├── __init__.py                    # 패키지 초기화 및 ControlConfig / PiCameraONNXVisionSource 노출
├── config.py                      # QA 튜닝 하이퍼파라미터, 맵 좌표, ONNX/카메라/ROI/MQTT/녹화 설정 집중 관리
├── vision_interface.py            # 파이카메라 추론 결과 패킷(VisionInferencePacket) 및 VisionSource 규격
├── onnx_vision_source.py          # [실전 기본] 라즈베리파이4 Picamera2(OpenCV 폴백) + ONNX Runtime 추론 모듈
├── roi_base.py                    # 공통 PolygonROI / ROIMap 구조 및 다각형 중첩 판정
├── roi_hardcoded.py               # [기본] 고정 카메라 탑뷰 픽셀 기반 29개 ROI 매핑 모듈
├── roi_homography.py              # [확장] 외곽 4점 원근 변환 자동 그리드 생성 및 캘리브레이션 도구
├── map_graph.py                   # 3x4 그래프, 장애물 디바운싱, 비전 차량 위치 주 추적 및 MQTT 크로스체크
├── ring_buffer.py                 # 고정 크기 링버퍼 (COMM_TIMEOUT 기반 정지 포화 / 끊김 / 복원 감시)
├── path_planner.py                # BFS 최단 경로 탐색 및 (start_cmd + 교차로별 commands) 1:1 변환
├── state_machine.py               # IDLE / NORMAL / DETOUR_WAIT / BLOCKED_WAIT / REVERSING / ARRIVED 제어
├── mqtt_client.py                 # 스레드 안전 paho-mqtt(QoS 1) 클라이언트 및 오프라인 Mock 클라이언트
├── visualizer.py                  # OpenCV 오버레이 합성 및 헤드리스 주행 영상 자동 녹화(logs/*.mp4)
├── qa_logger.py                   # 콘솔 및 타임스탬프 파일 로그 설정(logs/*.log)
├── orchestrator.py                # 하위 컴포넌트 조립 및 콜백 연결(ControlOrchestrator)
├── demo_simulator.py              # 개발/QA용 가상 시나리오 단독 시뮬레이터
├── main.py                        # 5단계 관제 아키텍처 파이프라인 흐름을 구동하는 최상위 진입점
├── logs/                          # 실행 시 QA 로그(.log) 및 주행 녹화 영상(.mp4) 저장 폴더
└── tests/
    └── test_control_logic.py      # 가상 파이카 주행 검증, 시나리오 테스트 및 주석 컨벤션 AST 자동 검사
```

---

## 2. 담당 파트별 빠른 연동 가이드

### A. 관제 보드(Raspberry Pi 4) 환경 구축 및 실전 실행
`onnx_int8_dynamic.onnx` (`1×3×320×320` 입력, `{0: 'human', 1: 'box', 2: 'pallet', 3: 'forklift', 4: 'obstacle'}`) 가중치와 `Picamera2`(미설치 시 `cv2.VideoCapture` 자동 폴백)를 결합한 [`onnx_vision_source.py`](./onnx_vision_source.py)가 [`main.py`](./main.py)에 기본 연결되어 있습니다.

```bash
# 1) 시스템 패키지 및 브로커 설치 (최초 1회)
sudo apt update
sudo apt install -y python3-venv python3-pip python3-numpy python3-opencv python3-picamera2 mosquitto mosquitto-clients

# 2) 업로드한 control_logic 폴더로 이동 후 가상환경 생성 및 패키지 설치
cd ~/control_logic
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install --upgrade pip
pip install --only-binary=:all: onnxruntime paho-mqtt

# 3) 파이카메라 + ONNX 추론 + MQTT 관제 메인 루프 즉시 실행
python main.py
```

- **대상 장애물 클래스 필터링**: `config.py`의 `OBSTACLE_CLASS_NAMES = ("human", "box", "forklift")`에 해당하는 탐지 객체가 경로(노드/섹터 ROI) 상에 위치하면 장애물로 판정하며, `agv_bboxes`는 빈 리스트(`[]`)로 전달되어 MQTT `passed_node` 기반 위치 추론이 자동 동작합니다.
- **커스텀 비전 소스 주입**: 필요 시 `vision_interface.py`의 `VisionSource` 프로토콜을 구현해 `run_control_pipeline(config, vision_source=...)`에 직접 주입할 수도 있습니다.

### B. 파이카(AGV) 주행·통신 담당자 (MQTT 프로토콜)
- **수신 토픽 (`agv/control/cmd`, QoS 1)**:
  ```json
  {
    "cmd_type": "PATH",
    "start_cmd": "B",
    "nodes": ["N2", "N3", "N7", "N8", "N12"],
    "commands": ["L", "R", "L", "R", "P"],
    "timestamp": 1732920005.456
  }
  ```
  - **단일 실행 규칙 (예외 분기 불필요)**:
    1. 메시지 수신 즉시 `execute(payload["start_cmd"])`를 1회 수행합니다. (`"P"`이면 즉시 GPIO 정지)
    2. 이후 전진 중이든 후진 중이든 **센서가 교차로를 감지할 때마다** 순서대로 `nodes[i]` 도착으로 간주하고 `execute(commands[i])`를 동일하게 호출합니다.
       - `"S"`: 회전 없이 전진 구동
       - `"L"`: 교차로 정지 → 좌회전 90° → 전진 구동
       - `"R"`: 교차로 정지 → 우회전 90° → 전진 구동
       - `"B"`: 교차로에서 회전 없이 직선 후진 구동 (차체 정면 방향 유지)
       - `"P"`: 정지

- **송신 토픽 (`agv/car/status`, QoS 1, 주기 `0.2~0.5초`)**:
  ```json
  {
    "state": "MOVING",
    "passed_node": "N2",
    "node_seq": 1,
    "timestamp": 1732920000.456
  }
  ```
  - `agv_bboxes`가 제공되면 비전 위치와 크로스체크하고, **파이카 미학습 모델(`agv_bboxes=[]`) 사용 시에는 `passed_node`와 하달 경로를 결합해 현재 노드 및 기진입 섹터를 즉시 자동 추론**합니다 (`node_seq`는 교차로 감지 시마다 `+1` 증가 권장 — 상세 주의사항은 [`POTENTIAL_ISSUES_AND_NOTES.md`](./POTENTIAL_ISSUES_AND_NOTES.md) 참고).

### C. QA 및 현장 튜닝 담당자
1. **파라미터 조정**: [`config.py`](./config.py) 상단 `[상수구역 1~6]`에서 `RING_BUFFER_SIZE`(기본 `4`), `COMM_TIMEOUT`(기본 `1.0`), `OBSTACLE_ON_FRAMES`(기본 `5`), `DETOUR_THRESHOLD`(기본 `2`), `ROI_MODE` 등을 수정합니다.
2. **ROI 설정 비교**:
   - 고정 픽셀 수정: [`roi_hardcoded.py`](./roi_hardcoded.py)의 `HARDCODED_NODE_POLYGONS` / `HARDCODED_SECTOR_POLYGONS` 수정
   - 4점 클릭 자동 생성:
     ```bash
     python roi_homography.py --image topview_sample.jpg
     ```
3. **단독 시뮬레이션 및 단위 테스트 실행 (`control_logic/` 폴더 내부 기준)**:
   ```bash
   # 전체 단위 테스트 + 코딩 주석 컨벤션 자동 검증
   python -m unittest discover -s tests -v

   # 카메라/브로커 없이 전 과정 가상 주행 및 logs/ 녹화 테스트
   python demo_simulator.py --roi-mode HARDCODED
   ```

---

## 3. 프로젝트 코딩 주석 컨벤션

누구든 코드를 열었을 때 일관된 위치에서 역할을 바로 확인할 수 있도록 아래 **4계층 주석 컨벤션**을 강제합니다.  
(`tests/test_control_logic.py`의 `TestCodingConventionDocstrings`가 모든 `.py` 파일을 AST로 자동 검사합니다.)

1. **모듈(파일) 최상단 Docstring**
   ```python
   """
   모듈이름: example_module.py
   역할: 본 파일이 시스템에서 담당하는 핵심 책임을 요약합니다.
   주요구성:
       - ExampleClass (클래스): 주요 클래스/함수 요약
   연동모듈:
       - config.py (참조/호출 관계 설명)
   """
   ```

2. **클래스 / 데이터클래스 / Enum / 프로토콜 Docstring**
   ```python
   class ExampleClass:
       """
       클래스이름: ExampleClass
       기능: 클래스의 목적과 책임을 설명합니다.
       주요속성:
           attr_name (Type): 속성 설명 (없으면 '없음' 명시)
       주요메서드:
           method_name: 핵심 공개 메서드 요약 (선택)
       """
   ```

3. **함수 / 메서드 Docstring**
   ```python
   def example_func(arg1: int) -> bool:
       """
       함수이름: example_func
       기능: 함수의 구체적인 동작을 설명합니다.
       인자:
           arg1 (int): 인자 설명 (없으면 '없음' 명시)
       리턴값:
           bool: 반환값 설명 (없으면 'None: 반환값 없음' 명시)
       """
   ```

4. **모듈 상수 구역**
   - 파일 상단 `# [상수구역] ...` 블록 주석으로 상수의 의미, 단위, 수정이 필요한 상황을 명시합니다.
