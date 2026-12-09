"""라즈베리파이에서 ONNX 모델 하나의 추론 속도·메모리를 잰다 (랜덤 입력, 모델 추론만).

사용: python bench.py <model.onnx>
 - 메모리(rss)가 섞이지 않도록 모델마다 따로 실행한다.
 - 필요: pip install onnxruntime numpy psutil
"""
import sys, os, time
import numpy as np
import onnxruntime as ort
import psutil

path = sys.argv[1]
WARMUP, RUNS, THREADS = 10, 100, 4

opt = ort.SessionOptions()
opt.intra_op_num_threads = THREADS
sess = ort.InferenceSession(path, opt, providers=["CPUExecutionProvider"])
inp = sess.get_inputs()[0]
x = np.random.rand(1, 3, 320, 320).astype(np.float32)

for _ in range(WARMUP):
    sess.run(None, {inp.name: x})

ts = []
for _ in range(RUNS):
    t = time.perf_counter()
    sess.run(None, {inp.name: x})
    ts.append((time.perf_counter() - t) * 1000)

ts = np.array(ts)
rss = psutil.Process(os.getpid()).memory_info().rss / 1e6
print(f"{path} | size {os.path.getsize(path)/1e6:.1f}MB | mean {ts.mean():.1f}ms | "
      f"p95 {np.percentile(ts, 95):.1f}ms | fps {1000/ts.mean():.1f} | rss {rss:.0f}MB")
