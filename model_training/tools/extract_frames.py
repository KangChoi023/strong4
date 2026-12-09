"""
영상에서 학습용 프레임 추출 (3인칭 촬영용 개선판)

하는 일
  1) 일정 간격으로 프레임 뽑기 (--fps)
  2) 쓸모없는 프레임 자동 제외
     - 빈 프레임: 거의 단색(검정/회색/초록)이거나 깨진 프레임 (--blank)
     - 흔들린 프레임 (--blur)
     - 직전에 저장한 것과 거의 같은 프레임 (--diff)
     - 녹화 시작 직후 몇 초 (--skip-start)  ※ 스트림 녹화 앞부분 깨짐 대비
  3) 모든 프레임을 같은 영역(ROI)으로 잘라서 같은 크기로 저장 (--roi, --size)

사용 예
  # ① 처음 한 번: 마우스로 시연장 영역을 드래그해서 ROI 값 얻기
  python extract_frames.py --video C:/data/raw/run01.ts --pick-roi

  # ② 위에서 나온 ROI 값으로 폴더 안 영상 전부 추출
  python extract_frames.py --video C:/data/raw --out C:/data/frames --fps 1 --roi 0.05 0.30 0.80 0.65

필요 패키지: pip install opencv-python
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

VIDEO_EXT = {".mp4", ".avi", ".mov", ".mkv", ".h264", ".ts", ".m4v"}


def sharpness(gray):
    return cv2.Laplacian(gray, cv2.CV_64F).var()          # 작을수록 흐림


def mean_diff(a, b):
    return float(np.mean(cv2.absdiff(a, b)))              # 두 프레임 평균 차이 (0~255)


def is_blank(frame, gray, th):
    """거의 단색인 프레임(검정/회색/초록 깨짐)인지"""
    if gray.std() < th:                                   # 밝기 변화가 거의 없음 = 빈 화면
        return True
    b, g, r = cv2.split(frame)
    if g.mean() > r.mean() + 40 and g.mean() > b.mean() + 40 and gray.std() < th * 3:
        return True                                       # 초록색 깨짐 프레임
    return False


def crop_roi(frame, roi):
    """roi = (x, y, w, h) 화면 전체를 1로 본 비율"""
    if roi is None:
        return frame
    H, W = frame.shape[:2]
    x, y, w, h = roi
    x1, y1 = int(x * W), int(y * H)
    x2, y2 = int((x + w) * W), int((y + h) * H)
    return frame[y1:y2, x1:x2]


def pick_roi(video_path, skip_start):
    cap = cv2.VideoCapture(str(video_path))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    cap.set(cv2.CAP_PROP_POS_FRAMES, int(fps * max(skip_start, 1)))
    ok, frame = cap.read()
    cap.release()
    if not ok:
        raise SystemExit("영상을 읽을 수 없어요.")
    print("시연장 영역을 마우스로 드래그한 뒤 Enter (취소: c)")
    x, y, w, h = cv2.selectROI("ROI 선택", frame, showCrosshair=True)
    cv2.destroyAllWindows()
    H, W = frame.shape[:2]
    vals = (x / W, y / H, w / W, h / H)
    print("\n이 값을 --roi 뒤에 붙여 쓰세요 (학습·실제 인식 모두 같은 값 사용):")
    print("  --roi " + " ".join(f"{v:.3f}" for v in vals))


def extract(video_path, out_dir, a, roi):
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        print(f"[건너뜀] 열 수 없음: {video_path}")
        return 0

    src_fps = cap.get(cv2.CAP_PROP_FPS)
    if not src_fps or src_fps > 120:                      # ts 파일 fps 오류 보정
        src_fps = 30
    step = max(1, round(src_fps / a.fps))
    skip_frames = int(src_fps * a.skip_start)
    prefix = video_path.stem                              # 파일명 앞에 영상 이름 → 영상 단위로 나누기 쉬움
    out_dir.mkdir(parents=True, exist_ok=True)

    idx = saved = n_blank = n_blur = n_same = 0
    last_small = None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if idx >= skip_frames and idx % step == 0:
            img = crop_roi(frame, roi)
            if a.size:                                    # 크기 통일 (가로 기준, 비율 유지)
                h, w = img.shape[:2]
                img = cv2.resize(img, (a.size, round(h * a.size / w)))
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            small = cv2.resize(gray, (160, 90))

            if is_blank(img, gray, a.blank):
                n_blank += 1
            elif sharpness(gray) < a.blur:
                n_blur += 1
            elif last_small is not None and mean_diff(small, last_small) < a.diff:
                n_same += 1
            else:
                name = out_dir / f"{prefix}_{idx:06d}.jpg"
                cv2.imencode(".jpg", img)[1].tofile(str(name))   # 한글 경로 대응
                last_small = small
                saved += 1
        idx += 1

    cap.release()
    print(f"{video_path.name}: 저장 {saved} / 빈 프레임 {n_blank} / 흐림 {n_blur} / 비슷함 {n_same}")
    return saved


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--video", required=True, help="영상 파일 또는 영상이 든 폴더")
    p.add_argument("--out", help="프레임 저장 폴더")
    p.add_argument("--fps", type=float, default=1.0, help="초당 뽑을 장수 (기본 1)")
    p.add_argument("--blank", type=float, default=8.0, help="밝기 표준편차가 이보다 작으면 빈 프레임 (기본 8)")
    p.add_argument("--blur", type=float, default=60.0, help="선명도가 이보다 낮으면 제외 (기본 60, 끄려면 0)")
    p.add_argument("--diff", type=float, default=4.0, help="직전 저장본과 차이가 이보다 작으면 제외 (기본 4)")
    p.add_argument("--skip-start", type=float, default=2.0, help="영상 앞부분 몇 초 건너뛰기 (기본 2)")
    p.add_argument("--roi", type=float, nargs=4, metavar=("X", "Y", "W", "H"),
                   help="잘라낼 영역 (비율). --pick-roi로 값 확인")
    p.add_argument("--size", type=int, default=0, help="저장 가로 크기 통일 (예: 640, 0=원본 유지)")
    p.add_argument("--pick-roi", action="store_true", help="마우스로 ROI 고르기")
    a = p.parse_args()

    src = Path(a.video)
    videos = sorted(f for f in src.iterdir() if f.suffix.lower() in VIDEO_EXT) if src.is_dir() else [src]

    if a.pick_roi:
        pick_roi(videos[0], a.skip_start)
        return
    if not a.out:
        raise SystemExit("--out 폴더를 지정하세요.")

    total = sum(extract(v, Path(a.out), a, a.roi) for v in videos)
    print(f"총 {total}장 저장 → {a.out}")


if __name__ == "__main__":
    main()
