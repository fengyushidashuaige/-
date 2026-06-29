"""Benchmark C NPU server."""
import subprocess, struct, numpy as np, time

frame = np.zeros((640, 640, 3), dtype=np.uint8)
frame[200:400, 200:400, :] = 128

proc = subprocess.Popen(["//tmp//npu_server"],
                        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE)

# Warmup
for _ in range(5):
    proc.stdin.write(frame.tobytes()); proc.stdin.flush()
    hdr = proc.stdout.read(8)
    no, fid = struct.unpack("<ii", hdr)
    for j in range(no):
        n_elems = struct.unpack("<I", proc.stdout.read(4))[0]
        proc.stdout.read(n_elems * 4)

# Benchmark
t0 = time.time()
n = 100
for i in range(n):
    proc.stdin.write(frame.tobytes()); proc.stdin.flush()
    hdr = proc.stdout.read(8)
    no, fid = struct.unpack("<ii", hdr)
    for j in range(no):
        n_elems = struct.unpack("<I", proc.stdout.read(4))[0]
        proc.stdout.read(n_elems * 4)

elapsed = time.time() - t0
print(f"C server: {elapsed/n*1000:.1f}ms = {n/elapsed:.1f} FPS")
proc.terminate()
