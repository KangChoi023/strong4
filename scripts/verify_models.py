"""
받은 모델 파일(.pt / .onnx)을 하나씩 돌려서 정상 동작을 확인하는 스크립트

하는 일
  1. 각 모델을 불러와서 입력/출력 형태 확인 (.onnx)
  2. 테스트 이미지(또는 영상)에 추론 → 감지 결과 이미지 저장, 클래스별 감지 개수 출력
  3. 평균 추론 시간(ms) 측정
  4. (선택) data.yaml 이 있으면 같은 조건으로 mAP 측정
  5. 결과를 verify_results.csv 로 저장

설치
  pip install ultralytics onnxruntime

실행 예 (저장소 폴더에서)
  python scripts/verify_models.py --source test_images
  python scripts/verify_models.py --source test.mp4
  python scripts/verify_models.py --source test_images --data data.yaml
"""
import argparse
import csv
import time
from pathlib import Path

import cv2
from ultralytics import YOLO

IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp"}
VID_EXT = {".mp4", ".avi", ".mov", ".mkv"}


def load_frames(source: Path, max_frames: int):
    """이미지 폴더, 이미지 1장, 영상 파일에서 프레임을 최대 max_frames장 읽기"""
    frames = []
    if source.is_dir():
        for p in sorted(source.iterdir()):
            if p.suffix.lower() in IMG_EXT:
                frames.append(cv2.imread(str(p)))
            if len(frames) >= max_frames:
                break
    elif source.suffix.lower() in IMG_EXT:
        frames.append(cv2.imread(str(source)))
    elif source.suffix.lower() in VID_EXT:
        cap = cv2.VideoCapture(str(source))
        while len(frames) < max_frames:
            ok, f = cap.read()
            if not ok:
                break
            frames.append(f)
        cap.release()
    frames = [f for f in frames if f is not None]
    if not frames:
        raise SystemExit(f"[오류] '{source}' 에서 이미지/프레임을 읽지 못했어요.")
    return frames


def onnx_info(path: Path):
    """ONNX 모델의 입력/출력 이름과 형태"""
    import onnxruntime as ort
    s = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    i, o = s.get_inputs()[0], s.get_outputs()[0]
    return f"in {i.name}{i.shape} / out {o.shape}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights-dir", default="weights/quant_first_person_v2")
    ap.add_argument("--source", required=True, help="테스트 이미지 폴더, 이미지 1장, 또는 영상 파일")
    ap.add_argument("--data", default=None, help="data.yaml 경로 (있으면 mAP도 측정)")
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--conf", type=float, default=0.4)
    ap.add_argument("--max-frames", type=int, default=50)
    ap.add_argument("--out", default="runs/verify")
    args = ap.parse_args()

    wdir = Path(args.weights_dir)
    models = sorted([p for p in wdir.iterdir() if p.suffix in {".pt", ".onnx"}])
    # model.onnx 는 onnx_fp32.onnx 와 같은 파일이라 중복 측정 제외
    models = [p for p in models if p.name != "model.onnx"]
    frames = load_frames(Path(args.source), args.max_frames)
    print(f"테스트 프레임 {len(frames)}장, 모델 {len(models)}개\n")

    rows = []
    for path in models:
        name = path.stem
        print(f"=== {name} ===")
        row = {"모델": name, "용량MB": round(path.stat().st_size / 1e6, 1)}
        try:
            if path.suffix == ".onnx":
                row["입출력"] = onnx_info(path)
                print("  ", row["입출력"])

            model = YOLO(str(path), task="detect")
            names = model.names

            # 워밍업 (첫 추론은 느려서 측정에서 제외)
            for _ in range(3):
                model(frames[0], imgsz=args.imgsz, conf=args.conf, verbose=False)

            save_dir = Path(args.out) / name
            save_dir.mkdir(parents=True, exist_ok=True)
            counts, times = {}, []
            for k, f in enumerate(frames):
                t0 = time.perf_counter()
                r = model(f, imgsz=args.imgsz, conf=args.conf, verbose=False)[0]
                times.append((time.perf_counter() - t0) * 1000)
                for c in r.boxes.cls.tolist():
                    counts[names[int(c)]] = counts.get(names[int(c)], 0) + 1
                if k < 5:  # 앞 5장만 결과 이미지 저장
                    cv2.imwrite(str(save_dir / f"{k:02d}.jpg"), r.plot())

            row["평균ms"] = round(sum(times) / len(times), 1)
            row["FPS"] = round(1000 / row["평균ms"], 1)
            row["감지개수"] = ", ".join(f"{k}:{v}" for k, v in sorted(counts.items())) or "없음"
            print(f"   평균 {row['평균ms']} ms ({row['FPS']} FPS) / 감지 {row['감지개수']}")

            if args.data:
                m = model.val(data=args.data, imgsz=args.imgsz, batch=1, rect=False,
                              conf=0.001, iou=0.7, device="cpu", verbose=False, plots=False)
                row["mAP50"] = round(m.box.map50, 3)
                row["mAP50_95"] = round(m.box.map, 3)
                print(f"   mAP50 {row['mAP50']} / mAP50-95 {row['mAP50_95']}")
            row["상태"] = "정상"
        except Exception as e:
            row["상태"] = f"오류: {e}"
            print("   [오류]", e)
        rows.append(row)
        print()

    keys = ["모델", "상태", "용량MB", "평균ms", "FPS", "mAP50", "mAP50_95", "감지개수", "입출력"]
    out_csv = Path(args.out) / "verify_results.csv"
    with open(out_csv, "w", newline="", encoding="utf-8-sig") as fp:
        w = csv.DictWriter(fp, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print(f"결과 저장: {out_csv}")
    print(f"감지 결과 이미지: {args.out}/<모델이름>/")


if __name__ == "__main__":
    main()
