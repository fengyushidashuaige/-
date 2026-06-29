"""Read binary output from fast_yolo and display detections + positions."""
import struct, sys, time, subprocess, signal

LABELS = ["person","bicycle","car","motorcycle","airplane","bus","train","truck",
"boat","traffic light","fire hydrant","stop sign","parking meter","bench","bird",
"cat","dog","horse","sheep","cow","elephant","bear","zebra","giraffe","backpack",
"umbrella","handbag","tie","suitcase","frisbee","skis","snowboard","sports ball",
"kite","baseball bat","baseball glove","skateboard","surfboard","tennis racket",
"bottle","wine glass","cup","fork","knife","spoon","bowl","banana","apple",
"sandwich","orange","broccoli","carrot","hot dog","pizza","donut","cake","chair",
"couch","potted plant","bed","dining table","toilet","tv","laptop","mouse",
"remote","keyboard","cell phone","microwave","oven","toaster","sink",
"refrigerator","book","clock","vase","scissors","teddy bear","hair drier","toothbrush"]


def run():
    proc = subprocess.Popen(["//tmp//fast_yolo"],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE)
    # Pass stderr through
    import threading
    def show_stderr():
        for line in proc.stderr:
            print("[C]", line.decode().rstrip(), flush=True)
    threading.Thread(target=show_stderr, daemon=True).start()

    print("Viewer running... Press Ctrl+C to stop")
    t0 = time.time()
    frames = 0
    total_dets = 0

    try:
        while True:
            # Read frame header: frame_idx(4B) + n_dets(1B)
            hdr = proc.stdout.read(5)
            if len(hdr) < 5:
                break
            frame_idx = struct.unpack("<I", hdr[:4])[0]
            n_dets = hdr[4]
            frames += 1
            total_dets += n_dets

            # Read detections
            dets_str = []
            for _ in range(n_dets):
                data = proc.stdout.read(19)  # cls(1) + coords(8) + conf(2) + dist(4) + angle(4)
                if len(data) < 19:
                    break
                cls_id = data[0]
                x1, y1, x2, y2 = struct.unpack("<HHHH", data[1:9])
                conf = struct.unpack("<H", data[9:11])[0] / 65535.0
                dist_m = struct.unpack("<f", data[11:15])[0]
                angle_deg = struct.unpack("<f", data[15:19])[0]
                label = LABELS[cls_id] if cls_id < 80 else f"cls{cls_id}"
                dets_str.append(
                    f"  {label:15s} conf={conf:.2f} | "
                    f"box=({x1},{y1},{x2},{y2}) | "
                    f"dist={dist_m:.2f}m angle={angle_deg:.1f}°")

            # Print frame summary
            elapsed = time.time() - t0
            fps = frames / elapsed
            if n_dets > 0:
                print(f"[{frame_idx:5d}] {n_dets} detections @ {fps:.1f} FPS")
                for s in dets_str:
                    print(s)

    except KeyboardInterrupt:
        pass
    finally:
        proc.terminate()
        elapsed = time.time() - t0
        print(f"\nTotal: {frames} frames, {total_dets} detections, "
              f"{frames/elapsed:.1f} FPS")


if __name__ == "__main__":
    run()
