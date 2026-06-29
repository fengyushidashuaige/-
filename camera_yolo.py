#!/usr/bin/env python3
"""Real-time YOLOv5s camera inference on RK3588 NPU using ctypes."""

import ctypes
import cv2
import numpy as np
import os
import sys
import config
from ctypes import (
    c_int, c_uint32, c_int32, c_uint64, c_int64,
    c_uint8, c_int8, c_float, c_char, c_void_p, c_size_t,
    POINTER, Structure, byref, cast, sizeof
)

# ── Config ──────────────────────────────────────────────────────
MODEL_PATH = "/tmp/yolov5s-640-640.rknn"
LABEL_PATH = "/usr/local/bin/model/coco_80_labels_list.txt"
def _find_camera():
    """Auto-detect USB camera device."""
    import subprocess, glob
    configured = f"/dev/video{config.CAMERA_DEVICE}"
    if os.path.exists(configured):
        return configured
    # Try to find by name first
    for dev in sorted(glob.glob("/dev/video*")):
        if not dev.replace("/dev/video", "").isdigit():
            continue
        try:
            import fcntl, struct
            fd = open(dev, "rb")
            # v4l2_capability struct
            cap = fcntl.ioctl(fd, 0x80685600, b" " * 256)  # VIDIOC_QUERYCAP
            card = cap[8:40].decode(errors="ignore").strip("\x00")
            fd.close()
            if "USB" in card or "HBVCAM" in card or "Camera" in card:
                return dev
        except:
            pass
    return configured

CAMERA_DEV = _find_camera()
IMG_SIZE = 640
CONF_THRESH = 0.25
NMS_THRESH = 0.45
MAX_DETECTIONS = 300

# YOLOv5s COCO anchors
ANCHORS = [
    [[10, 13], [16, 30], [33, 23]],      # stride 8
    [[30, 61], [62, 45], [59, 119]],     # stride 16
    [[116, 90], [156, 198], [373, 326]], # stride 32
]
STRIDES = [8, 16, 32]


# ── RKNN API structs ────────────────────────────────────────────
class rknn_input_output_num(Structure):
    _fields_ = [("n_input", c_uint32), ("n_output", c_uint32)]


class rknn_tensor_attr(Structure):
    _fields_ = [
        ("index", c_uint32),
        ("n_dims", c_uint32),
        ("dims", c_uint32 * 16),
        ("name", c_char * 256),
        ("n_elems", c_uint32),
        ("size", c_uint32),
        ("fmt", c_int),
        ("type", c_int),
        ("qnt_type", c_int),
        ("fl", c_int8),
        ("zp", c_int32),
        ("scale", c_float),
        ("w_stride", c_uint32),
        ("size_with_stride", c_uint32),
        ("pass_through", c_uint8),
        ("h_stride", c_uint32),
    ]


class rknn_input(Structure):
    _fields_ = [
        ("index", c_uint32),
        ("buf", c_void_p),
        ("size", c_uint32),
        ("pass_through", c_uint8),
        ("type", c_int),
        ("fmt", c_int),
    ]


class rknn_output(Structure):
    _fields_ = [
        ("want_float", c_uint8),
        ("is_prealloc", c_uint8),
        ("index", c_uint32),
        ("buf", c_void_p),
        ("size", c_uint32),
    ]


class rknn_run_extend(Structure):
    _fields_ = [
        ("frame_id", c_uint64),
        ("non_block", c_int32),
        ("timeout_ms", c_int32),
        ("fence_fd", c_int32),
    ]


class rknn_output_extend(Structure):
    _fields_ = [("frame_id", c_uint64)]


class rknn_init_extend(Structure):
    _fields_ = [
        ("ctx", c_uint32),
        ("real_model_offset", c_int32),
        ("real_model_size", c_uint32),
        ("reserved", c_uint8 * 120),
    ]


class rknn_sdk_version(Structure):
    _fields_ = [
        ("api_version", c_char * 256),
        ("drv_version", c_char * 256),
    ]


class yolo_box(Structure):
    _fields_ = [
        ("left", c_int32),
        ("top", c_int32),
        ("right", c_int32),
        ("bottom", c_int32),
        ("score", c_float),
        ("cls_idx", c_int32),
    ]


# ── RKNN class ──────────────────────────────────────────────────
class RKNN:
    RKNN_QUERY_IN_OUT_NUM = 0
    RKNN_QUERY_INPUT_ATTR = 1
    RKNN_QUERY_OUTPUT_ATTR = 2
    RKNN_QUERY_SDK_VERSION = 5

    RKNN_TENSOR_INT8 = 2
    RKNN_TENSOR_UINT8 = 3
    RKNN_TENSOR_FLOAT32 = 0
    RKNN_TENSOR_NHWC = 1
    RKNN_TENSOR_NCHW = 0
    RKNN_TENSOR_QNT_AFFINE = 2
    RKNN_FLAG_ASYNC_MASK = 0x00000004

    def __init__(self):
        self.ctx = c_uint32(0)
        self.lib = ctypes.CDLL("/usr/lib/librknnrt.so")

        # rknn_init
        self.lib.rknn_init.argtypes = [
            POINTER(c_uint32), c_void_p, c_uint32, c_uint32,
            POINTER(rknn_init_extend),
        ]
        self.lib.rknn_init.restype = c_int

        # rknn_destroy
        self.lib.rknn_destroy.argtypes = [c_uint32]
        self.lib.rknn_destroy.restype = c_int

        # rknn_query
        self.lib.rknn_query.argtypes = [
            c_uint32, c_int, c_void_p, c_uint32,
        ]
        self.lib.rknn_query.restype = c_int

        # rknn_inputs_set
        self.lib.rknn_inputs_set.argtypes = [
            c_uint32, c_uint32, POINTER(rknn_input),
        ]
        self.lib.rknn_inputs_set.restype = c_int

        # rknn_run
        self.lib.rknn_run.argtypes = [
            c_uint32, POINTER(rknn_run_extend),
        ]
        self.lib.rknn_run.restype = c_int

        # rknn_outputs_get
        self.lib.rknn_outputs_get.argtypes = [
            c_uint32, c_uint32, POINTER(rknn_output),
            POINTER(rknn_output_extend),
        ]
        self.lib.rknn_outputs_get.restype = c_int

        # rknn_outputs_release
        self.lib.rknn_outputs_release.argtypes = [
            c_uint32, c_uint32, POINTER(rknn_output),
        ]
        self.lib.rknn_outputs_release.restype = c_int

        self.input_attrs = []
        self.output_attrs = []
        self.model_input_w = 0
        self.model_input_h = 0
        self.output_sizes = []

        # Async pipeline state
        self._async = False
        self._primed = False
        self._inp_prealloc = None
        self._out_structs = None
        self._run_ext = None
        self._out_ext = None

    def load(self, model_data_or_path, async_mode=True):
        """Load RKNN model from file path. async_mode enables DMA/NPU overlap."""
        path = model_data_or_path.encode("utf-8") + b"\x00"
        flag = self.RKNN_FLAG_ASYNC_MASK if async_mode else 0
        ret = self.lib.rknn_init(byref(self.ctx), path, 0, flag, None)
        if ret != 0:
            raise RuntimeError(f"rknn_init failed: {ret}")
        self._async = async_mode
        self._query_info()

        if self._async:
            # Pre-allocate output structs
            n_out = len(self.output_attrs)
            self._out_structs = (rknn_output * n_out)()
            for i in range(n_out):
                self._out_structs[i].want_float = 1
                self._out_structs[i].is_prealloc = 0
                self._out_structs[i].index = i
                self._out_structs[i].buf = None
                self._out_structs[i].size = 0
            self._run_ext = rknn_run_extend()
            self._out_ext = rknn_output_extend()

        return self

    def _query_info(self):
        # Get in/out num
        num = rknn_input_output_num()
        ret = self.lib.rknn_query(
            self.ctx, self.RKNN_QUERY_IN_OUT_NUM, byref(num), sizeof(num))
        if ret != 0:
            raise RuntimeError(f"query in_out_num failed: {ret}")

        # Query input attrs
        for i in range(num.n_input):
            attr = rknn_tensor_attr()
            attr.index = i
            ret = self.lib.rknn_query(
                self.ctx, self.RKNN_QUERY_INPUT_ATTR, byref(attr), sizeof(attr))
            if ret != 0:
                raise RuntimeError(f"query input attr[{i}] failed: {ret}")
            self.input_attrs.append(attr)
            self.model_input_w = attr.dims[2] if attr.fmt == 1 else attr.dims[3]
            self.model_input_h = attr.dims[1] if attr.fmt == 1 else attr.dims[2]
            print(f"  Input [{i}]: {attr.dims[0]}x{attr.dims[1]}x{attr.dims[2]}x{attr.dims[3]}, "
                  f"fmt={attr.fmt}, type={attr.type}, scale={attr.scale}, zp={attr.zp}")

        # Query output attrs
        for i in range(num.n_output):
            attr = rknn_tensor_attr()
            attr.index = i
            ret = self.lib.rknn_query(
                self.ctx, self.RKNN_QUERY_OUTPUT_ATTR, byref(attr), sizeof(attr))
            if ret != 0:
                raise RuntimeError(f"query output attr[{i}] failed: {ret}")
            self.output_attrs.append(attr)
            self.output_sizes.append(attr.n_elems)
            print(f"  Output[{i}]: {attr.dims[0]}x{attr.dims[1]}x{attr.dims[2]}x{attr.dims[3]}, "
                  f"scale={attr.scale}, zp={attr.zp}")

        print(f"  Model input: {self.model_input_w}x{self.model_input_h}")

    def run(self, image_bgr):
        """Run inference on BGR image (numpy array HxWx3 uint8).

        In async mode, overlaps DMA input of NEXT frame with NPU compute
        of CURRENT frame, achieving ~2x throughput vs sync mode.
        """
        target = self.model_input_w

        # Preprocess: resize + BGR->RGB + uint8->int8
        img = cv2.resize(image_bgr, (target, target))
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        img_int8 = (img.astype(np.int16) - 128).astype(np.int8)
        img_int8 = np.ascontiguousarray(img_int8)

        if not self._async:
            return self._run_sync(img_int8)

        # Async pipeline mode
        n_out = len(self.output_attrs)

        if not self._primed:
            # First frame: set input + run (blocking) + get output
            self._prime_input(img_int8)
            self.lib.rknn_run(self.ctx, None)
            result = self._get_outputs()
            self._primed = True
            self._next_img = img_int8
            return result

        # Normal async cycle:
        # 1. Launch NPU for CURRENT (queued) frame (non-blocking)
        # 2. DMA NEXT frame input (overlaps with NPU)
        # 3. Block until CURRENT frame output ready, copy back
        self._run_ext.non_block = 1
        self.lib.rknn_run(self.ctx, byref(self._run_ext))

        # DMA next frame while NPU is busy
        self._prime_input(img_int8)

        # Block until current done + DMA out
        result = self._get_outputs()
        self._next_img = img_int8

        return result

    def _prime_input(self, img_int8):
        """Set input tensor (initiates DMA to NPU)."""
        inp = rknn_input()
        inp.index = 0
        inp.buf = img_int8.ctypes.data_as(c_void_p)
        inp.size = img_int8.nbytes
        inp.pass_through = 0
        inp.type = self.RKNN_TENSOR_INT8
        inp.fmt = self.RKNN_TENSOR_NHWC
        ret = self.lib.rknn_inputs_set(self.ctx, 1, byref(inp))
        if ret != 0:
            raise RuntimeError(f"rknn_inputs_set failed: {ret}")

    def _get_outputs(self):
        """Block until NPU done, copy outputs to numpy, release."""
        n_out = len(self.output_attrs)
        # Allocate output structs if not done yet (sync mode)
        if self._out_structs is None:
            self._out_structs = (rknn_output * n_out)()
            self._out_ext = rknn_output_extend()
        # Reset output structs
        for i in range(n_out):
            self._out_structs[i].want_float = 1
            self._out_structs[i].is_prealloc = 0
            self._out_structs[i].index = i
            self._out_structs[i].buf = None
            self._out_structs[i].size = 0

        ret = self.lib.rknn_outputs_get(self.ctx, n_out,
                                        self._out_structs, byref(self._out_ext))
        if ret != 0:
            raise RuntimeError(f"rknn_outputs_get failed: {ret}")

        results = []
        for i in range(n_out):
            n_elems = self.output_attrs[i].n_elems
            if self._out_structs[i].buf is None:
                raise RuntimeError(f"Output[{i}] buf is NULL")
            arr = np.ctypeslib.as_array(
                ctypes.cast(self._out_structs[i].buf,
                            POINTER(c_float * n_elems)).contents,
                shape=(n_elems,))
            results.append(arr.copy())

        self.lib.rknn_outputs_release(self.ctx, n_out, self._out_structs)
        return results

    def _run_sync(self, img_int8):
        """Original synchronous inference path."""
        inp = rknn_input()
        inp.index = 0
        inp.buf = img_int8.ctypes.data_as(c_void_p)
        inp.size = img_int8.nbytes
        inp.pass_through = 0
        inp.type = self.RKNN_TENSOR_INT8
        inp.fmt = self.RKNN_TENSOR_NHWC

        ret = self.lib.rknn_inputs_set(self.ctx, 1, byref(inp))
        if ret != 0:
            raise RuntimeError(f"rknn_inputs_set failed: {ret}")

        ret = self.lib.rknn_run(self.ctx, None)
        if ret != 0:
            raise RuntimeError(f"rknn_run failed: {ret}")

        return self._get_outputs()

    def close(self):
        if self.ctx.value != 0:
            self.lib.rknn_destroy(self.ctx)
            self.ctx.value = 0


# ── YOLO post-processing ────────────────────────────────────────
def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -20, 20)))


def nms(boxes, scores, thresh):
    """Simple NMS."""
    if len(boxes) == 0:
        return []
    x1 = boxes[:, 0]
    y1 = boxes[:, 1]
    x2 = boxes[:, 2]
    y2 = boxes[:, 3]
    areas = (x2 - x1 + 1) * (y2 - y1 + 1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        w = np.maximum(0.0, xx2 - xx1 + 1)
        h = np.maximum(0.0, yy2 - yy1 + 1)
        inter = w * h
        ovr = inter / (areas[i] + areas[order[1:]] - inter)
        inds = np.where(ovr <= thresh)[0]
        order = order[inds + 1]
    return keep


def postprocess(outputs, img_w, img_h, conf_thresh, nms_thresh):
    """Decode YOLOv5 outputs — only decode class scores for high-objectness cells."""
    scale = min(IMG_SIZE / img_w, IMG_SIZE / img_h)
    pad_w = (IMG_SIZE - img_w * scale) / 2
    pad_h = (IMG_SIZE - img_h * scale) / 2

    all_boxes = []
    all_scores = []
    all_cls = []

    for layer_idx, out in enumerate(outputs):
        stride = STRIDES[layer_idx]
        anchors = np.array(ANCHORS[layer_idx], dtype=np.float32)
        grid_h = IMG_SIZE // stride
        grid_w = IMG_SIZE // stride

        # Reshape to [3, 85, gh, gw]
        n_out = out.reshape(3, 85, grid_h, grid_w)

        tx = n_out[:, 0, :, :]
        ty = n_out[:, 1, :, :]
        tw = n_out[:, 2, :, :]
        th = n_out[:, 3, :, :]
        obj_logit = n_out[:, 4, :, :]
        cls_logits = n_out[:, 5:85, :, :]  # [3, 80, gh, gw]

        # Step 1: Compute objectness
        obj = sigmoid(obj_logit)  # [3, gh, gw]

        # Step 2: Get top-K objectness positions per layer
        K = min(70, grid_h * grid_w * 3)
        flat_obj = obj.ravel()
        top_idx = np.argpartition(-flat_obj, K)[:K]
        top_idx = top_idx[flat_obj[top_idx] > 0.01]
        if len(top_idx) == 0:
            continue

        # Decode flat index -> [a, gy, gx]
        top_a = top_idx // (grid_h * grid_w)
        rest = top_idx % (grid_h * grid_w)
        top_gy = rest // grid_w
        top_gx = rest % grid_w

        # Gather selected positions
        sel_tx = tx[top_a, top_gy, top_gx]
        sel_ty = ty[top_a, top_gy, top_gx]
        sel_tw = tw[top_a, top_gy, top_gx]
        sel_th = th[top_a, top_gy, top_gx]
        sel_obj = obj[top_a, top_gy, top_gx]

        # Decode box centers (model space -> original image)
        sx = sigmoid(sel_tx) * 2 - 0.5
        sy = sigmoid(sel_ty) * 2 - 0.5
        sw_dim = (sigmoid(sel_tw) * 2) ** 2
        sh_dim = (sigmoid(sel_th) * 2) ** 2

        aw = anchors[top_a, 0]
        ah = anchors[top_a, 1]

        bx = ((sx + top_gx) * stride - pad_w) / scale
        by = ((sy + top_gy) * stride - pad_h) / scale
        bw = (sw_dim * aw) / scale
        bh = (sh_dim * ah) / scale

        # Step 3: Class scores only for selected positions
        # cls_logits: [3, 80, gh, gw] -> gather [K, 80]
        sel_cls_logits = cls_logits[top_a, :, top_gy, top_gx]  # [K, 80]
        sel_cls = sigmoid(sel_cls_logits)
        sel_scores = sel_obj[:, np.newaxis] * sel_cls  # [K, 80]

        # Step 4: Filter + clip to image bounds
        ki, ci = np.where(sel_scores > conf_thresh)
        for ii, cc in zip(ki, ci):
            _x1 = bx[ii] - bw[ii] / 2
            _y1 = by[ii] - bh[ii] / 2
            _x2 = bx[ii] + bw[ii] / 2
            _y2 = by[ii] + bh[ii] / 2
            # Clip
            x1c = max(0.0, _x1)
            y1c = max(0.0, _y1)
            x2c = min(float(img_w), _x2)
            y2c = min(float(img_h), _y2)
            # Skip if center is outside image (letterbox padding artifact)
            cx = (_x1 + _x2) / 2
            cy = (_y1 + _y2) / 2
            if cy < -100 or cy > img_h + 100 or cx < -100 or cx > img_w + 100:
                continue
            # Skip if clipped box is too small
            if x2c - x1c < 5 or y2c - y1c < 5:
                continue
            all_boxes.append([x1c, y1c, x2c, y2c])
            all_scores.append(float(sel_scores[ii, cc]))
            all_cls.append(int(cc))

    if not all_boxes:
        return np.empty((0, 4)), np.empty(0), np.empty(0, dtype=np.int32)

    boxes = np.array(all_boxes, dtype=np.float32)
    scores = np.array(all_scores, dtype=np.float32)
    cls_ids = np.array(all_cls, dtype=np.int32)

    # NMS per class
    keep = np.zeros(len(boxes), dtype=bool)
    for c in np.unique(cls_ids):
        mask = cls_ids == c
        idx = np.where(mask)[0]
        nms_idx = nms(boxes[idx], scores[idx], nms_thresh)
        keep[idx[nms_idx]] = True

    keep_idx = np.where(keep)[0]
    order = np.argsort(-scores[keep_idx])
    keep_idx = keep_idx[order[:MAX_DETECTIONS]]

    return boxes[keep_idx], scores[keep_idx], cls_ids[keep_idx]


# ── Main ────────────────────────────────────────────────────────
def main():
    import time
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--display", action="store_true",
                        help="Show window (needs display attached to board)")
    parser.add_argument("--save-video", type=str, default=None,
                        help="Save output video to path, e.g. /tmp/out.avi")
    parser.add_argument("--duration", type=int, default=300,
                        help="Run duration in seconds (default 300)")
    parser.add_argument("--print-every", type=int, default=30,
                        help="Print stats every N frames")
    args = parser.parse_args()

    # Load labels
    if os.path.exists(LABEL_PATH):
        with open(LABEL_PATH) as f:
            labels = [line.strip() for line in f.readlines()]
    else:
        labels = [str(i) for i in range(80)]

    # Load model
    print("Loading RKNN model...")
    rknn = RKNN()
    rknn.load(MODEL_PATH)

    # Open camera
    print(f"Opening camera {CAMERA_DEV}...")
    cap = cv2.VideoCapture(CAMERA_DEV, cv2.CAP_V4L2)
    if not cap.isOpened():
        print("FAIL: cannot open camera")
        sys.exit(1)

    # Enable auto-focus (OpenCV may reset it)
    import subprocess
    subprocess.run(["v4l2-ctl", "-d", CAMERA_DEV, "-c", "focus_auto=1"],
                   capture_output=True)

    # Capture at 1080p for better quality, then resize in code
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    cap.set(cv2.CAP_PROP_FPS, 30)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fps = cap.get(cv2.CAP_PROP_FPS)
    print(f"Camera: {actual_w}x{actual_h} @ {int(actual_fps)}fps")

    # Video writer
    video_out = None
    if args.save_video:
        fourcc = cv2.VideoWriter_fourcc(*"XVID")
        video_out = cv2.VideoWriter(args.save_video, fourcc, 20.0, (actual_w, actual_h))
        print(f"Saving video to {args.save_video}")

    print(f"Running for {args.duration}s... Press Ctrl+C to stop early.")

    frame_count = 0
    t0 = time.time()
    infer_total = 0.0
    detect_counts = []

    try:
        while time.time() - t0 < args.duration:
            ok, frame = cap.read()
            if not ok:
                print("Frame read failed")
                continue
            frame_count += 1

            # Inference
            t_infer = time.time()
            outputs = rknn.run(frame)
            infer_total += time.time() - t_infer

            # Post-process
            boxes, scores, cls_ids = postprocess(
                outputs, frame.shape[1], frame.shape[0],
                CONF_THRESH, NMS_THRESH)
            detect_counts.append(len(boxes))

            # Draw boxes with distance and angle
            h, w = frame.shape[:2]
            fx, fy = 800.0, 800.0  # approximate focal length
            cx, cy = w / 2, h / 2
            # Rough reference heights in meters for distance estimation
            ref_h = {"person": 1.70, "car": 1.5, "motorcycle": 1.4, "bicycle": 1.0,
                     "bus": 3.0, "truck": 3.5, "airplane": 6.0, "boat": 1.0,
                     "bird": 0.3, "cat": 0.4, "dog": 0.5, "horse": 1.5,
                     "cow": 1.4, "elephant": 3.0, "bear": 1.5, "zebra": 1.6}

            for box, score, cls_id in zip(boxes, scores, cls_ids):
                x1 = max(0, int(box[0]))
                y1 = max(0, int(box[1]))
                x2 = min(w - 1, int(box[2]))
                y2 = min(h - 1, int(box[3]))
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)

                # Distance and angle estimate
                pixel_h = y2 - y1
                cls_name = labels[cls_id]
                ref = ref_h.get(cls_name, 1.0)
                dist_m = (fy * ref) / max(pixel_h, 1.0)
                mid_x = (x1 + x2) / 2
                angle_deg = np.arctan2(mid_x - cx, fx) * 180 / np.pi

                label = f"{cls_name} {score:.2f}"
                info = f"{dist_m:.1f}m {angle_deg:.0f}deg"
                (tw, th), _ = cv2.getTextSize(
                    label, cv2.FONT_HERSHEY_SIMPLEX, 0.4, 1)
                cv2.rectangle(frame, (x1, y1 - th - 4),
                              (x1 + tw, y1), (0, 255, 0), -1)
                cv2.putText(frame, label, (x1, y1 - 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
                # Distance info below box
                cv2.putText(frame, info, (x1, y2 + 14),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)

            # FPS overlay
            elapsed = time.time() - t0
            fps = frame_count / elapsed
            avg_infer = infer_total / frame_count * 1000
            cv2.putText(frame, f"FPS:{fps:.1f} NPU:{avg_infer:.1f}ms",
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

            # Print stats
            if frame_count % args.print_every == 0:
                avg_det = np.mean(detect_counts[-args.print_every:]) if detect_counts else 0
                print(f"  [{frame_count:4d}] FPS:{fps:.1f}  "
                      f"NPU:{avg_infer:.1f}ms  detections:{len(boxes):2d}  "
                      f"avg@30:{avg_det:.1f}")

            # Save frame
            if video_out:
                video_out.write(frame)

            # Display
            if args.display:
                cv2.imshow("YOLOv5s RK3588", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    break
                elif key == ord('s'):
                    cv2.imwrite("/tmp/yolo_screenshot.jpg", frame)
                    print("  Screenshot saved to /tmp/yolo_screenshot.jpg")

    except KeyboardInterrupt:
        print("\nInterrupted by user")

    finally:
        elapsed = time.time() - t0
        fps = frame_count / elapsed if frame_count > 0 else 0
        avg_infer = infer_total / frame_count * 1000 if frame_count > 0 else 0
        avg_det = np.mean(detect_counts) if detect_counts else 0

        rknn.close()
        cap.release()
        if video_out:
            video_out.release()
            print(f"Video saved: {args.save_video}")
        cv2.destroyAllWindows()

        print(f"\n{'='*50}")
        print(f"  Frames:   {frame_count}")
        print(f"  Runtime:  {elapsed:.1f}s")
        print(f"  FPS:      {fps:.1f}")
        print(f"  NPU avg:  {avg_infer:.1f}ms")
        print(f"  Det/frame:{avg_det:.1f}")
        print(f"{'='*50}")


if __name__ == "__main__":
    main()
