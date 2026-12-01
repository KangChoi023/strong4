"""ONNX 모델을 YOLO 형식 평가셋으로 채점한다 (onnxruntime + numpy + cv2만 사용).

사용: python3 -I eval_onnx.py <model.onnx> <eval_dir> <out.json> [threads]
 - eval_dir 안에 images/, labels/ 가 있어야 한다.
 - 전처리: 비율 유지 letterbox(320, 회색 114) -> BGR2RGB -> 0~1 -> CHW   (README 규칙)
 - 후처리: conf 0.001 로 거른 뒤 클래스별 NMS(iou 0.7, max_det 300)  (ultralytics val 기본값과 동일)
 - 매칭: IoU 기준으로 신뢰도 순 그리디 매칭, GT 하나는 한 번만 매칭
"""
import sys, os, glob, json, time
import numpy as np
import cv2
import onnxruntime as ort

IMGSZ = 320
NC = 5
NAMES = ["human", "box", "pallet", "forklift", "obstacle"]
IOUV = np.linspace(0.5, 0.95, 10)


INTERP = os.environ.get("INTERP", "linear")   # linear | area  (ultralytics val 은 축소 시 area)
MULTI = os.environ.get("MULTI", "0") == "1"   # ultralytics val 은 multi_label=True


def letterbox(img):
    h, w = img.shape[:2]
    r = min(IMGSZ / h, IMGSZ / w)
    nh, nw = int(round(h * r)), int(round(w * r))
    flag = cv2.INTER_AREA if (INTERP == "area" and r < 1) else cv2.INTER_LINEAR
    resized = cv2.resize(img, (nw, nh), interpolation=flag)
    top = (IMGSZ - nh) // 2
    left = (IMGSZ - nw) // 2
    canvas = np.full((IMGSZ, IMGSZ, 3), 114, np.uint8)
    canvas[top:top + nh, left:left + nw] = resized
    return canvas, r, left, top


def nms_classwise(boxes, scores, cls, iou_thr, max_det=300):
    keep_all = []
    order_all = np.argsort(-scores)
    # 클래스별 NMS: 클래스마다 큰 오프셋을 더해 서로 겹치지 않게 만든 뒤 한 번에 처리
    off = cls.astype(np.float32)[:, None] * 4096.0
    b = boxes + off
    order = order_all
    while len(order) and len(keep_all) < max_det:
        i = order[0]
        keep_all.append(i)
        if len(order) == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(b[i, 0], b[rest, 0]); yy1 = np.maximum(b[i, 1], b[rest, 1])
        xx2 = np.minimum(b[i, 2], b[rest, 2]); yy2 = np.minimum(b[i, 3], b[rest, 3])
        inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
        a_i = (b[i, 2] - b[i, 0]) * (b[i, 3] - b[i, 1])
        a_r = (b[rest, 2] - b[rest, 0]) * (b[rest, 3] - b[rest, 1])
        iou = inter / (a_i + a_r - inter + 1e-9)
        order = rest[iou <= iou_thr]
    return np.array(keep_all, dtype=int)


def predict(sess, inp_name, img, conf_thr=0.001, nms_iou=0.7):
    h0, w0 = img.shape[:2]
    lb, r, left, top = letterbox(img)
    x = lb[:, :, ::-1].astype(np.float32) / 255.0
    x = np.ascontiguousarray(x.transpose(2, 0, 1))[None]
    out = sess.run(None, {inp_name: x})[0][0].T          # (2100, 9): cx cy w h + 5 class scores
    box = out[:, :4]
    sc = out[:, 4:4 + NC]
    if MULTI:   # 앵커 하나가 클래스별로 여러 개의 박스를 낼 수 있음
        ai, cid = np.where(sc > conf_thr)
        box, conf = box[ai], sc[ai, cid]
    else:
        cid = sc.argmax(1)
        conf = sc[np.arange(len(sc)), cid]
        m = conf > conf_thr
        box, conf, cid = box[m], conf[m], cid[m]
    if len(box) == 0:
        return np.zeros((0, 6), np.float32)
    xyxy = np.stack([box[:, 0] - box[:, 2] / 2, box[:, 1] - box[:, 3] / 2,
                     box[:, 0] + box[:, 2] / 2, box[:, 1] + box[:, 3] / 2], 1)
    k = nms_classwise(xyxy, conf, cid, nms_iou)
    xyxy, conf, cid = xyxy[k], conf[k], cid[k]
    # letterbox 좌표 -> 원본 좌표
    xyxy[:, [0, 2]] = (xyxy[:, [0, 2]] - left) / r
    xyxy[:, [1, 3]] = (xyxy[:, [1, 3]] - top) / r
    xyxy[:, [0, 2]] = np.clip(xyxy[:, [0, 2]], 0, w0)
    xyxy[:, [1, 3]] = np.clip(xyxy[:, [1, 3]], 0, h0)
    return np.concatenate([xyxy, conf[:, None], cid[:, None]], 1).astype(np.float32)


def load_gt(lbl_path, w, h):
    if not os.path.exists(lbl_path):
        return np.zeros((0, 5), np.float32)
    rows = [l.split() for l in open(lbl_path).read().strip().splitlines() if l.strip()]
    if not rows:
        return np.zeros((0, 5), np.float32)
    a = np.array(rows, dtype=np.float32)
    c, cx, cy, bw, bh = a[:, 0], a[:, 1] * w, a[:, 2] * h, a[:, 3] * w, a[:, 4] * h
    return np.stack([c, cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2], 1)


def iou_mat(a, b):
    xx1 = np.maximum(a[:, None, 0], b[None, :, 0]); yy1 = np.maximum(a[:, None, 1], b[None, :, 1])
    xx2 = np.minimum(a[:, None, 2], b[None, :, 2]); yy2 = np.minimum(a[:, None, 3], b[None, :, 3])
    inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
    aa = (a[:, 2] - a[:, 0]) * (a[:, 3] - a[:, 1]); bb = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
    return inter / (aa[:, None] + bb[None, :] - inter + 1e-9)


def match(pred, gt):
    """한 이미지에서 예측별로 IoU 기준 10개에서 TP 여부를 구한다. 클래스가 같은 것끼리만 매칭."""
    tp = np.zeros((len(pred), len(IOUV)), bool)
    if len(pred) == 0 or len(gt) == 0:
        return tp
    ious = iou_mat(pred[:, :4], gt[:, 1:5])
    same = pred[:, 5:6] == gt[None, :, 0]
    ious = ious * same
    order = np.argsort(-pred[:, 4])
    for t, thr in enumerate(IOUV):
        used = np.zeros(len(gt), bool)
        for i in order:
            cand = np.where((ious[i] >= thr) & ~used)[0]
            if len(cand):
                j = cand[np.argmax(ious[i, cand])]
                used[j] = True
                tp[i, t] = True
    return tp


def ap_from_pr(rec, prec):
    mrec = np.concatenate([[0.0], rec, [1.0]])
    mpre = np.concatenate([[1.0], prec, [0.0]])
    mpre = np.flip(np.maximum.accumulate(np.flip(mpre)))
    x = np.linspace(0, 1, 101)
    return np.trapezoid(np.interp(x, mrec, mpre), x) if hasattr(np, "trapezoid") else np.trapz(np.interp(x, mrec, mpre), x)


def smooth(y, f=0.1):
    nf = round(len(y) * f * 2) // 2 + 1
    p = np.ones(nf // 2)
    yp = np.concatenate((p * y[0], y, p * y[-1]), 0)
    return np.convolve(yp, np.ones(nf) / nf, mode="valid")


def main():
    model, edir = sys.argv[1:3]
    out_json = sys.argv[3] if len(sys.argv) > 3 else "result_" + os.path.basename(model) + ".json"
    threads = int(sys.argv[4]) if len(sys.argv) > 4 else 2
    so = ort.SessionOptions(); so.intra_op_num_threads = threads
    sess = ort.InferenceSession(model, so, providers=["CPUExecutionProvider"])
    inp = sess.get_inputs()[0].name

    imgs = sorted(glob.glob(os.path.join(edir, "images", "*")))
    records = []        # (pred, gt, name)
    times = []
    for p in imgs:
        img = cv2.imread(p)
        if img is None:
            continue
        h, w = img.shape[:2]
        gt = load_gt(os.path.join(edir, "labels", os.path.splitext(os.path.basename(p))[0] + ".txt"), w, h)
        t = time.perf_counter()
        pred = predict(sess, inp, img)
        times.append((time.perf_counter() - t) * 1000)
        records.append((pred, gt, os.path.basename(p)))

    n_gt = np.zeros(NC, int)
    for _, gt, _ in records:
        for c in gt[:, 0].astype(int):
            n_gt[c] += 1

    # 전체 예측을 모아 TP 판정
    allp, alltp = [], []
    for pred, gt, _ in records:
        tp = match(pred, gt)
        allp.append(pred); alltp.append(tp)
    P = np.concatenate(allp) if allp else np.zeros((0, 6))
    TP = np.concatenate(alltp) if alltp else np.zeros((0, 10), bool)

    res = {"model": os.path.basename(model), "n_images": len(records), "n_gt": {NAMES[c]: int(n_gt[c]) for c in range(NC)},
           "infer_ms_mean_pc": round(float(np.mean(times)), 1)}

    present = [c for c in range(NC) if n_gt[c] > 0]
    # ---- AP / mAP (ultralytics val 방식: conf>=0.001, 정답이 있는 클래스만 평균) ----
    ap = np.zeros((NC, 10))
    grid = np.linspace(0, 1, 1000)
    pc_curve = np.zeros((NC, 1000)); rc_curve = np.zeros((NC, 1000)); f1_curve = np.zeros((NC, 1000))
    for c in present:
        m = P[:, 5] == c
        conf_c, tp_c = P[m, 4], TP[m]
        o = np.argsort(-conf_c); conf_c, tp_c = conf_c[o], tp_c[o]
        tpc = np.cumsum(tp_c, 0); fpc = np.cumsum(~tp_c, 0)
        for t in range(10):
            rec = tpc[:, t] / (n_gt[c] + 1e-16)
            prec = tpc[:, t] / (tpc[:, t] + fpc[:, t] + 1e-16)
            ap[c, t] = ap_from_pr(rec, prec) if len(rec) else 0.0
        # IoU 0.5 기준 P/R 곡선 (낮은 conf -> 높은 conf 로 보간)
        rec50 = tpc[:, 0] / (n_gt[c] + 1e-16); prec50 = tpc[:, 0] / (tpc[:, 0] + fpc[:, 0] + 1e-16)
        if len(conf_c):
            rc_curve[c] = np.interp(-grid, -conf_c, rec50, left=0)
            pc_curve[c] = np.interp(-grid, -conf_c, prec50, left=1)
        f1_curve[c] = 2 * pc_curve[c] * rc_curve[c] / (pc_curve[c] + rc_curve[c] + 1e-16)
    res["mAP50"] = round(float(ap[present, 0].mean()), 4)
    res["mAP50_95"] = round(float(ap[present].mean()), 4)
    res["AP50"] = {NAMES[c]: round(float(ap[c, 0]), 4) for c in present}
    # ultralytics 가 표에 쓰는 P/R: 클래스 평균 F1 이 최대인 conf 지점
    i = int(smooth(f1_curve[present].mean(0), 0.1).argmax())
    res["ultra_style"] = {"conf_at_maxF1": round(float(grid[i]), 3),
                          "R_all": round(float(rc_curve[present, i].mean()), 4),
                          "P_all": round(float(pc_curve[present, i].mean()), 4),
                          "R": {NAMES[c]: round(float(rc_curve[c, i]), 4) for c in present},
                          "P": {NAMES[c]: round(float(pc_curve[c, i]), 4) for c in present}}

    # ---- 고정 conf 에서의 재현율/정밀도 (IoU 0.5) : 실제 배포 설정과 같은 조건 ----
    res["fixed_conf"] = {}
    for thr in (0.25, 0.4, 0.5):
        r, pr, tp_n, fp_n, fn_n = {}, {}, {}, {}, {}
        for c in present:
            m = (P[:, 5] == c) & (P[:, 4] >= thr)
            tp_c = int(TP[m, 0].sum()); fp_c = int((~TP[m, 0]).sum())
            r[NAMES[c]] = round(tp_c / n_gt[c], 4)
            pr[NAMES[c]] = round(tp_c / (tp_c + fp_c), 4) if tp_c + fp_c else 0.0
            tp_n[NAMES[c]] = tp_c; fp_n[NAMES[c]] = fp_c; fn_n[NAMES[c]] = int(n_gt[c] - tp_c)
        res["fixed_conf"][str(thr)] = {"recall": r, "precision": pr, "TP": tp_n, "FP": fp_n, "FN": fn_n}

    # ---- conf 0.4 기준 human 미탐/오탐 이미지 목록 (실제 동작 테스트용 사례) ----
    miss, fa = [], []
    for pred, gt, name in records:
        sel = pred[pred[:, 4] >= 0.4]
        g = gt[gt[:, 0] == 0]; pr_h = sel[sel[:, 5] == 0]
        if len(g):
            if len(pr_h) == 0:
                miss.append(name)
            else:
                ious = iou_mat(g[:, 1:5], pr_h[:, :4])
                if (ious.max(1) < 0.5).any():
                    miss.append(name)
        if len(pr_h):
            if len(g) == 0 or (iou_mat(pr_h[:, :4], g[:, 1:5]).max(1) < 0.5).any():
                fa.append(name)
    res["human_miss_images_conf0.4"] = miss
    res["human_falsealarm_images_conf0.4"] = fa
    json.dump(res, open(out_json, "w"), ensure_ascii=False, indent=1)
    u, f4 = res["ultra_style"], res["fixed_conf"]["0.4"]
    print(f"model: {res['model']}   images: {res['n_images']}   human GT: {res['n_gt']['human']}")
    print(f"  mAP50 (approx): {res['mAP50']}   mAP50-95 (approx): {res['mAP50_95']}")
    print(f"  [same as yolo val 'R'] recall at best-F1 conf -> all: {u['R_all']}   human: {u['R']['human']}")
    print(f"  human at conf 0.4 -> recall: {f4['recall']['human']}   precision: {f4['precision']['human']}")
    print(f"  per-class recall at conf 0.4: " + "  ".join(f"{k}={v}" for k, v in f4["recall"].items()))
    print(f"  saved: {out_json}")


if __name__ == "__main__":
    main()
