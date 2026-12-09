"""
이미 뽑아둔 프레임 폴더에서 '거의 같은 사진'을 골라내는 스크립트
- 파일 이름 순서대로(= 영상 시간 순서) 보면서, 직전에 남긴 사진과 비교
- 바뀐 픽셀이 거의 없으면 중복으로 보고 _dup 폴더로 옮김 (삭제하지 않음 → 되돌리기 가능)
- 화면 전체 평균이 아니라 '바뀐 픽셀의 비율'로 판단해서,
  고정 카메라에서 작은 물체(PiCar 등)만 움직인 장면은 남김

사용 예
  python dedupe_frames.py C:/data/test/3view_frames
  python dedupe_frames.py C:/data/test/3view_frames --min-change 0.5   (더 엄격하게)
  python dedupe_frames.py C:/data/test/3view_frames --dry-run          (옮기지 않고 결과만 보기)

필요 패키지: pip install opencv-python
"""
import argparse
import shutil
from pathlib import Path

import cv2
import numpy as np

IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp"}


def load_small(path, width=320):
    img = cv2.imdecode(np.fromfile(str(path), np.uint8), cv2.IMREAD_GRAYSCALE)   # 한글 경로 대응
    if img is None:
        return None
    h, w = img.shape
    img = cv2.resize(img, (width, round(h * width / w)))
    return cv2.GaussianBlur(img, (5, 5), 0)          # 노이즈·압축 흔적 무시


def changed_ratio(a, b, pixel_th):
    """두 사진에서 밝기가 pixel_th 이상 바뀐 픽셀의 비율(%)"""
    if a.shape != b.shape:
        return 100.0
    return float((cv2.absdiff(a, b) > pixel_th).mean() * 100)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("folder", help="프레임 사진 폴더")
    p.add_argument("--min-change", type=float, default=0.3,
                   help="바뀐 픽셀이 이 비율(%%)보다 적으면 중복 (기본 0.3%%, 크게 할수록 많이 걸러짐)")
    p.add_argument("--pixel-th", type=int, default=25,
                   help="이만큼 이상 밝기가 바뀐 픽셀만 '바뀜'으로 셈 (기본 25)")
    p.add_argument("--dry-run", action="store_true", help="옮기지 않고 결과만 출력")
    a = p.parse_args()

    folder = Path(a.folder)
    files = sorted(f for f in folder.iterdir() if f.suffix.lower() in IMG_EXT)
    dup_dir = folder / "_dup"
    if not a.dry_run:
        dup_dir.mkdir(exist_ok=True)

    kept = dup = 0
    last, last_video = None, None
    for f in files:
        video = f.stem.rsplit("_", 1)[0]               # 파일명 앞부분 = 영상 이름 (extract_frames.py 규칙)
        img = load_small(f)
        if img is None:
            continue
        if last is not None and video == last_video and changed_ratio(img, last, a.pixel_th) < a.min_change:
            dup += 1
            if not a.dry_run:
                shutil.move(str(f), str(dup_dir / f.name))
            continue
        last, last_video = img, video                  # 영상이 바뀌면 비교 기준도 새로 시작
        kept += 1

    print(f"남김 {kept}장 / 중복 {dup}장" + (" (dry-run: 옮기지 않음)" if a.dry_run else f" → {dup_dir}"))
    print("※ 중복으로 옮긴 사진은 _dup 폴더에 있어요. 잘못 걸러졌으면 다시 꺼내면 됩니다.")


if __name__ == "__main__":
    main()
