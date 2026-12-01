"""Run two ONNX models on the same video (no torch / ultralytics needed).

usage: python pi_video_test.py <video> [step]
  needs eval_onnx.py in the same folder (it provides letterbox / decode / NMS).
  outputs (folder: out):
    fp32.mp4, nodecode.mp4   boxes drawn by each model
    frames.csv               per-frame human count of each model
    diff/*.jpg               frames where the two models counted humans differently (left fp32, right nodecode)
"""
import sys, os, csv
import numpy as np
import cv2
import onnxruntime as ort

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_onnx as ev

VIDEO = sys.argv[1]
STEP = int(sys.argv[2]) if len(sys.argv) > 2 else 1
MODELS = {"fp32": "onnx_fp32.onnx", "nodecode": "onnx_int8_static_nodecode.onnx"}
CONF = 0.4
COLORS = {0: (0, 0, 255), 1: (0, 160, 0), 2: (255, 120, 0), 3: (0, 200, 255), 4: (200, 0, 200)}

os.makedirs("out/diff", exist_ok=True)
sessions = {}
for k, path in MODELS.items():
    so = ort.SessionOptions()
    so.intra_op_num_threads = 4
    s = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
    sessions[k] = (s, s.get_inputs()[0].name)

cap = cv2.VideoCapture(VIDEO)
if not cap.isOpened():
    sys.exit("Cannot open video: " + VIDEO)
fps = (cap.get(cv2.CAP_PROP_FPS) or 30) / STEP
w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
writers = {k: cv2.VideoWriter(f"out/{k}.mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h)) for k in MODELS}

f = open("out/frames.csv", "w", newline="")
log = csv.writer(f)
log.writerow(["frame", "fp32_humans", "nodecode_humans", "fp32_maxconf", "nodecode_maxconf", "differs"])


def draw(frame, pred):
    img = frame.copy()
    for x1, y1, x2, y2, conf, c in pred:
        c = int(c)
        cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), COLORS.get(c, (255, 255, 255)), 2)
        cv2.putText(img, f"{ev.NAMES[c]} {conf:.2f}", (int(x1), max(12, int(y1) - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLORS.get(c, (255, 255, 255)), 1, cv2.LINE_AA)
    return img


i, n_diff, n_done = 0, 0, 0
while True:
    ok, frame = cap.read()
    if not ok:
        break
    if i % STEP:
        i += 1
        continue
    shown, stat = {}, {}
    for k, (sess, inp) in sessions.items():
        pred = ev.predict(sess, inp, frame, conf_thr=CONF)
        shown[k] = draw(frame, pred)
        writers[k].write(shown[k])
        hum = pred[pred[:, 5] == 0][:, 4]
        stat[k] = (len(hum), round(float(hum.max()), 3) if len(hum) else 0.0)
    diff = stat["fp32"][0] != stat["nodecode"][0]
    log.writerow([i, stat["fp32"][0], stat["nodecode"][0], stat["fp32"][1], stat["nodecode"][1], int(diff)])
    if diff:
        cv2.imwrite(f"out/diff/{i:06d}.jpg", cv2.hconcat([shown["fp32"], shown["nodecode"]]))
        n_diff += 1
    n_done += 1
    i += 1
    if n_done % 20 == 0:
        print("processed", n_done, "frames...", flush=True)

for wr in writers.values():
    wr.release()
f.close()
print(f"frames processed: {n_done} / frames where the two models differ: {n_diff} -> see the out folder")
