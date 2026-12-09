# model_training

스마트 피킹장 자율주행 물류 로봇 프로젝트의 **객체 탐지 모델 학습·양자화 코드**와 **데이터 전처리 도구**예요.
3인칭(천장 카메라)과 1인칭(로봇 전방 카메라) 모델을 같은 노트북으로 학습하고, 라즈베리파이용 INT8 ONNX로 변환해요.

## 폴더 구성

```
model_training/
 ├─ README.md
 ├─ notebooks/
 │   └─ 학습_양자화_소스코드.ipynb   # Part 1 학습·모델 비교 / Part 2 양자화·배포
 └─ tools/
     ├─ extract_frames.py            # 영상 → 학습용 프레임 추출 (ROI 자르기, 불량 프레임 제외)
     └─ dedupe_frames.py             # 추출한 프레임의 중복 제거
```

## 최종 모델

| 구분 | 모델 | 입력 크기 | 양자화 | 클래스 (번호 순서) | ONNX 출력 모양 |
|---|---|---|---|---|---|
| 3인칭 (천장) | YOLO26n | 256 | INT8 nodecode | 0 forklift · 1 box · 2 Picar · 3 agv | `[1, 8, 1344]` |
| 1인칭 (전방) | YOLO26n | 320 | INT8 nodecode + Percentile 보정 | 0 human · 1 box · 2 forklift · 3 rack | `[1, 8, 2100]` |

- 두 모델 모두 용량 약 3.0MB이고, 후처리(NMS)는 기존 YOLOv8 형식과 같아요.
- 파이에서의 처리: 3인칭 `Picar`는 무시하고 랙 영역 좌표 안의 `box`는 경로 판단에서 제외해요. 1인칭 `rack`은 제동하지 않아요.

## 실행 환경

- **Google Colab (GPU)** 기준이에요. Kaggle에서도 돌아가도록 경로를 자동으로 바꿔요. Drive 저장 부분은 Colab 전용이에요.
- 데이터는 Roboflow에서 내려받아요. 이미지는 용량 때문에 저장소에 넣지 않았어요.
- **API 키는 코드에 적지 않아요.** Colab 왼쪽의 🔑 **보안 비밀(Secrets)**에 아래 이름으로 등록하고 노트북 액세스를 켜 주세요.
  - `ROBOFLOW_API_KEY`, `ROBOFLOW_API_KEY2`, `ROBOFLOW_API_KEY3` (Roboflow 워크스페이스별 키)

## 노트북 실행 순서

셀 제목의 번호 순서대로 위에서부터 실행해요. 각 Part의 **0번 셀만 수정**하면 돼요.

### Part 1. 학습 · 모델 비교

| 셀 | 하는 일 |
|---|---|
| 0. 설정 | 사용할 데이터셋(`use=True/False`), 최종 클래스 `FINAL`, 입력 크기 `IMGSZ` |
| 1. 설치 + 환경 확인 | ultralytics, roboflow 설치 |
| 2. 데이터 내려받기 | Roboflow에서 `use=True`인 데이터셋 다운로드 |
| 3. 클래스 이름 기준으로 합치기 | 클래스 이름을 `FINAL` 기준으로 통일해 하나의 데이터셋으로 합침. `eval=True`인 데이터만 valid·test로 사용 |
| 4. 모델 비교 | `MODELS`의 모델을 같은 조건으로 학습 → 실제 데이터 test로 평가 → 표 + Drive 저장 |
| 5. 모델별 결과 확인 | 학습 그래프(과적합 확인), 클래스별 점수 |
| (분석) valid에서 놓친 box 확인 | 놓친 박스를 빨간 테두리로 표시해 원인 확인 |
| 6. 저장 | 학습 결과 폴더 압축 |

카메라별로 0번 셀과 4번 셀의 증강 값만 바꿔요.

| 설정 | 3인칭 | 1인칭 |
|---|---|---|
| `FINAL` | `["forklift", "box", "Picar", "agv"]` | `["human", "box", "forklift", "rack"]` |
| `IMGSZ` | 256 | 320 |
| 증강 (4번 셀) | `degrees=0, perspective=0, shear=0, scale=0.2, flipud=0.5` | `degrees=10, perspective=0.0005, shear=5, scale=0.6, flipud=0` |

### Part 2. 양자화 · 배포

| 셀 | 하는 일 |
|---|---|
| 0. 설정 | 변환할 `.pt` 경로 `PT`, 결과 이름 `NAME`, 변환 방식 `METHODS`, 보정·평가 데이터셋 |
| 1. 설치 + 환경 | ONNX 관련 패키지 설치, 학습 입력 크기 자동 확인 |
| 2. 보정용 사진 + 평가용 데이터 준비 | 데이터셋마다 보정 사진(`CALIB_PER_SOURCE`장)과 평가 사진 준비 |
| 3. 변환 함수 | dynamic, static(MinMax 등), nohead, nodecode, nodecode + Percentile 등록 |
| 4. 변환 실행 | `METHODS`에 적은 방식으로 변환 |
| 5. 성능 비교 | 방식별 용량, mAP, Recall, 추론 시간 표 |
| 5-1. test만 따로 평가 | 실제 시연장 test로 클래스별 Recall 비교 |
| 최종 모델만 남기기 | `KEEP`에 적은 파일만 남기고 나머지 ONNX 삭제 |
| 6+7. 전달용 파일 묶기 | 모델 + `data.yaml` + 평가 데이터 + 안내문을 zip으로 묶기 |

### 양자화 방식 요약

| 방식 | 결과 |
|---|---|
| dynamic | 정확도는 유지되지만 원본보다 느린 경우가 많음 |
| static (MinMax · Entropy · Percentile) | 출력 텐서에 좌표(0~320)와 점수(0~1)가 섞여 점수가 뭉개짐 (mAP 0 근처) |
| nohead | 검출 헤드 전체를 FP32로 남겨 해결, 하지만 모델에 따라 용량이 거의 안 줆 |
| **nodecode** | 헤드의 마지막 계산(DFL·Sigmoid·Concat)만 FP32 → 정확도 회복 + INT8 용량 |
| **nodecode + Percentile** | 보정 범위에서 극단값(상·하위 0.01%)을 잘라 1인칭 양자화 손실을 거의 없앰 |

## 사용한 데이터셋 (Roboflow 프로젝트 · 버전)

| 카메라 | 프로젝트 | 버전 | 사용 방식 |
|---|---|---|---|
| 3인칭 | `3-joz6r` (시연장 천장 카메라 직접 촬영) | v2 | train 2회 반복, **valid·test 전용(`eval=True`)** |
| 3인칭 | `forklift-pov-3` | v1 | train 최대 150장, 사람이 찍힌 사진 제외 |
| 3인칭 | `forklift-miniature` | v1 | train 보조 |
| 1인칭 | `1-vi2m7` (시연장 로봇 카메라 직접 촬영) | v2 | train 2회 반복 |
| 1인칭 | `1-njpou` (초근접 사람 촬영) | v1 | train 3회 반복 |
| 1인칭 | `ai-on-device-project` | v4 | train 보조 |
| 1인칭 | `human-figures-7dqlv` | v5 | train 보조 |
| 1인칭 | `forklift-pov-1` | v3 | train 보조, 사람이 찍힌 사진 제외 |

## 데이터 전처리 도구 (tools)

PC에서 실행해요. 필요 패키지: `pip install opencv-python numpy`

```bash
# 1) 남길 화면 영역(ROI) 고르기 → --roi 값이 출력됨
python tools/extract_frames.py --video "영상.mkv" --pick-roi

# 2) 프레임 추출 (1초에 1장, 빈 화면·흐린 화면·거의 같은 화면 자동 제외)
python tools/extract_frames.py --video 영상폴더 --out 프레임폴더 --fps 1 --roi 0.266 0.295 0.416 0.500

# 3) 중복 제거 (먼저 --dry-run으로 확인, 중복은 _dup 폴더로 이동)
python tools/dedupe_frames.py 프레임폴더 --dry-run
python tools/dedupe_frames.py 프레임폴더 --region 0 0.5 1 0.5   # 화면 아래 절반만 비교
```

- 출력 파일 이름은 `영상이름_프레임번호.jpg`예요. train·valid·test를 **영상 단위로** 나눌 때 이 이름을 써요.
- 영상 경로에 띄어쓰기가 있으면 큰따옴표로 감싸 주세요.

## 주의

- 노트북의 `/content/drive/MyDrive/...` 경로는 개인 Google Drive 경로예요. 본인 환경에 맞게 바꿔 주세요.
- 같은 런타임에서 다른 카메라 모델을 이어서 학습하면 `runs_compare/` 결과가 덮어써져요. Drive 저장 이름을 카메라별로 다르게 두세요.
- 성능 비교의 추론 시간(ms)은 Colab CPU 기준이라 라즈베리파이와 달라요. 실제 속도는 파이에서 확인해요.
