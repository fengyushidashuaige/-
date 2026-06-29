/*
 * fast_yolo.c — Max-FPS YOLOv5s target detection + localization on RK3588
 *
 * Pipeline: V4L2 MJPG → libjpeg decode → resize → NPU async inference
 *           → YOLO decode + NMS → target localization output
 *
 * Build: gcc -O3 -o fast_yolo fast_yolo.c -lrknnrt -ljpeg -lrt -lm
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <signal.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>
#include <jpeglib.h>
#include "rknn_api.h"

static volatile sig_atomic_t running = 1;
static void on_signal(int s) { running = 0; }

// ── Config ──────────────────────────────────────────────────────
static char CAMERA_DEV[32] = "/dev/video0";

static int find_camera(void) {
    // Auto-detect USB camera: try /dev/video0..31, check name
    for (int i = 0; i < 32; i++) {
        snprintf(CAMERA_DEV, sizeof(CAMERA_DEV), "/dev/video%d", i);
        int fd = open(CAMERA_DEV, O_RDWR);
        if (fd < 0) continue;
        struct v4l2_capability cap;
        if (ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
            if (strstr((char*)cap.card, "USB") ||
                strstr((char*)cap.card, "HBVCAM")) {
                close(fd);
                return 0;
            }
        }
        close(fd);
    }
    return -1;
}
#define MODEL_PATH   "/tmp/yolov5s-640-640.rknn"
#define CAP_WIDTH    640
#define CAP_HEIGHT   480
#define CAP_FPS      120
#define MODEL_SIZE   640
#define CONF_THRESH  0.25f
#define NMS_THRESH   0.45f
#define TOP_K_PER_LAYER 70
#define MAX_DETECT   50

// Camera intrinsics (placeholder — calibrate for your camera)
#define FX  800.0f   // focal length in pixels
#define FY  800.0f
#define CX  (CAP_WIDTH / 2.0f)
#define CY  (CAP_HEIGHT / 2.0f)

// YOLOv5s anchors (COCO, in model-input space)
static const float ANCHORS[3][3][2] = {
    {{10, 13},  {16, 30},  {33, 23}},      // stride 8
    {{30, 61},  {62, 45},  {59, 119}},     // stride 16
    {{116, 90}, {156, 198}, {373, 326}},   // stride 32
};
static const int STRIDES[3] = {8, 16, 32};

// COCO labels (abbreviated for common drone targets)
static const char *LABELS[80] = {
    "person","bicycle","car","motorcycle","airplane","bus","train","truck","boat",
    "traffic light","fire hydrant","stop sign","parking meter","bench",
    "bird","cat","dog","horse","sheep","cow","elephant","bear","zebra","giraffe",
    "backpack","umbrella","handbag","tie","suitcase","frisbee","skis","snowboard",
    "sports ball","kite","baseball bat","baseball glove","skateboard","surfboard",
    "tennis racket","bottle","wine glass","cup","fork","knife","spoon","bowl",
    "banana","apple","sandwich","orange","broccoli","carrot","hot dog","pizza",
    "donut","cake","chair","couch","potted plant","bed","dining table","toilet",
    "tv","laptop","mouse","remote","keyboard","cell phone","microwave","oven",
    "toaster","sink","refrigerator","book","clock","vase","scissors",
    "teddy bear","hair drier","toothbrush",
};

// Reference heights for distance estimation (meters)
static const float REF_HEIGHTS[80] = {
    1.70, 1.0, 1.5, 1.4, 6.0, 3.0, 4.0, 3.5, 1.0,    // 0-8
    0.5, 0.3, 0.6, 0.2, 0.5,                           // 9-13
    0.3, 0.4, 0.5, 1.5, 0.6, 1.4, 3.0, 1.5, 1.6, 3.0, // 14-23
    0.4, 0.5, 0.3, 0.3, 0.4, 0.2, 1.5, 0.2,            // 24-31
    0.2, 0.2, 0.5, 0.2, 0.1, 0.1, 0.5,                 // 32-38
    0.6, 0.2, 0.2, 0.1, 0.1, 0.1, 0.1, 0.1,            // 39-46
    0.15,0.1, 0.15,0.08,0.15,0.1, 0.1,                 // 47-53
    0.1, 0.15,0.1, 0.5, 1.0, 0.4, 1.5, 0.8, 0.8,       // 54-62
    0.8, 0.3, 0.08,0.1, 0.3, 0.1, 0.3, 0.3,            // 63-70
    0.3, 0.5, 0.4, 0.6, 0.2, 0.15,0.2, 0.1,            // 71-78
    0.5,                                                 // 79: teddy bear
};  // toothbrush@80 omitted

// ── Types ───────────────────────────────────────────────────────
typedef struct {
    float x1, y1, x2, y2;
    float score;
    int cls;
} Detection;

typedef struct {
    Detection dets[MAX_DETECT];
    int count;
    double timestamp_ms;
} FrameResult;

// ── Math helpers ────────────────────────────────────────────────
static inline float sigmoid_f(float x) {
    return 1.0f / (1.0f + expf(-x));
}

static inline float clamp_f(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

// ── V4L2 MJPG capture ──────────────────────────────────────────
static int  cam_fd = -1;
static struct v4l2_buffer cam_bufinfo;
static void *cam_buf = NULL;
static size_t cam_buflen = 0;

static int camera_init(void) {
    cam_fd = open(CAMERA_DEV, O_RDWR);
    if (cam_fd < 0) { perror("open camera"); return -1; }

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(cam_fd, VIDIOC_G_FMT, &fmt);
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    fmt.fmt.pix.width  = CAP_WIDTH;
    fmt.fmt.pix.height = CAP_HEIGHT;
    fmt.fmt.pix.field  = V4L2_FIELD_ANY;
    if (ioctl(cam_fd, VIDIOC_S_FMT, &fmt) < 0) {
        perror("VIDIOC_S_FMT"); return -1;
    }

    struct v4l2_streamparm parm = {0};
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe.numerator = 1;
    parm.parm.capture.timeperframe.denominator = CAP_FPS;
    if (ioctl(cam_fd, VIDIOC_S_PARM, &parm) < 0) {
        perror("VIDIOC_S_PARM"); return -1;
    }

    struct v4l2_requestbuffers req = {0};
    req.count  = 4;
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(cam_fd, VIDIOC_REQBUFS, &req) < 0) {
        perror("VIDIOC_REQBUFS"); return -1;
    }

    // Map first buffer
    memset(&cam_bufinfo, 0, sizeof(cam_bufinfo));
    cam_bufinfo.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    cam_bufinfo.memory = V4L2_MEMORY_MMAP;
    cam_bufinfo.index  = 0;
    ioctl(cam_fd, VIDIOC_QUERYBUF, &cam_bufinfo);
    cam_buflen = cam_bufinfo.length;
    cam_buf = mmap(NULL, cam_buflen, PROT_READ | PROT_WRITE,
                   MAP_SHARED, cam_fd, cam_bufinfo.m.offset);

    // Queue and start
    ioctl(cam_fd, VIDIOC_QBUF, &cam_bufinfo);
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(cam_fd, VIDIOC_STREAMON, &type);

    fprintf(stderr, "Camera: %dx%d MJPG @ %d fps\n",
            fmt.fmt.pix.width, fmt.fmt.pix.height, CAP_FPS);
    return 0;
}

static int camera_grab(uint8_t **jpeg_data, size_t *jpeg_len) {
    // DQ current buffer
    ioctl(cam_fd, VIDIOC_DQBUF, &cam_bufinfo);
    *jpeg_data = (uint8_t*)cam_buf;
    *jpeg_len  = cam_bufinfo.bytesused;
    return 0;
}

static void camera_release(void) {
    // Re-queue buffer
    ioctl(cam_fd, VIDIOC_QBUF, &cam_bufinfo);
}

static void camera_close(void) {
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(cam_fd, VIDIOC_STREAMOFF, &type);
    munmap(cam_buf, cam_buflen);
    close(cam_fd);
}

// ── JPEG decode ─────────────────────────────────────────────────
static int jpeg_decode(uint8_t *jpeg_data, size_t jpeg_len,
                       uint8_t *rgb_out) {
    struct jpeg_decompress_struct cinfo;
    struct jpeg_error_mgr jerr;

    cinfo.err = jpeg_std_error(&jerr);
    jpeg_create_decompress(&cinfo);
    jpeg_mem_src(&cinfo, jpeg_data, jpeg_len);
    jpeg_read_header(&cinfo, TRUE);

    cinfo.out_color_space = JCS_EXT_BGR;  // OpenCV-compatible BGR
    jpeg_start_decompress(&cinfo);

    int row_stride = cinfo.output_width * cinfo.output_components;
    while (cinfo.output_scanline < cinfo.output_height) {
        uint8_t *row = rgb_out + cinfo.output_scanline * row_stride;
        jpeg_read_scanlines(&cinfo, &row, 1);
    }

    jpeg_finish_decompress(&cinfo);
    jpeg_destroy_decompress(&cinfo);
    return 0;
}

// ── Image preprocess ────────────────────────────────────────────
static void preprocess_bgr_to_int8(uint8_t *bgr, int src_w, int src_h,
                                   int8_t *out) {
    // Nearest-neighbor resize + BGR->RGB + uint8->int8
    // output: NHWC int8 [640, 640, 3]
    float sx = (float)src_w / MODEL_SIZE;
    float sy = (float)src_h / MODEL_SIZE;
    int ii = 0;
    for (int y = 0; y < MODEL_SIZE; y++) {
        int src_y = (int)(y * sy);
        if (src_y >= src_h) src_y = src_h - 1;
        uint8_t *row = bgr + src_y * src_w * 3;
        for (int x = 0; x < MODEL_SIZE; x++) {
            int src_x = (int)(x * sx);
            if (src_x >= src_w) src_x = src_w - 1;
            src_x *= 3;
            // BGR -> RGB + int8 quantization
            out[ii++] = (int8_t)((int)row[src_x + 2] - 128); // R
            out[ii++] = (int8_t)((int)row[src_x + 1] - 128); // G
            out[ii++] = (int8_t)((int)row[src_x + 0] - 128); // B
        }
    }
}

// ── NPU inference ───────────────────────────────────────────────
static rknn_context npu_ctx;
static rknn_input_output_num io_num;
static rknn_tensor_attr out_attr[3];
static int8_t *input_buf[2];  // double buffer
static int n_outputs;

static int npu_init(void) {
    FILE *f = fopen(MODEL_PATH, "rb");
    if (!f) { perror("fopen model"); return -1; }
    fseek(f, 0, SEEK_END);
    int sz = ftell(f); fseek(f, 0, SEEK_SET);
    void *mdata = malloc(sz);
    fread(mdata, 1, sz, f); fclose(f);

    int ret = rknn_init(&npu_ctx, mdata, sz, RKNN_FLAG_ASYNC_MASK, NULL);
    if (ret < 0) { fprintf(stderr, "rknn_init: %d\n", ret); return -1; }
    free(mdata);

    rknn_query(npu_ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
    n_outputs = io_num.n_output;

    for (int i = 0; i < n_outputs; i++) {
        out_attr[i].index = i;
        rknn_query(npu_ctx, RKNN_QUERY_OUTPUT_ATTR,
                   &out_attr[i], sizeof(rknn_tensor_attr));
    }

    int model_size = MODEL_SIZE * MODEL_SIZE * 3;
    input_buf[0] = malloc(model_size);
    input_buf[1] = malloc(model_size);

    return 0;
}

static void npu_close(void) {
    rknn_destroy(npu_ctx);
    free(input_buf[0]);
    free(input_buf[1]);
}

// ── YOLO postprocess ────────────────────────────────────────────
static int sort_by_score(const void *a, const void *b) {
    float sa = ((Detection*)a)->score;
    float sb = ((Detection*)b)->score;
    return (sa < sb) ? 1 : ((sa > sb) ? -1 : 0);
}

static float box_iou(float *a, float *b) {
    float x1 = fmaxf(a[0], b[0]), y1 = fmaxf(a[1], b[1]);
    float x2 = fminf(a[2], b[2]), y2 = fminf(a[3], b[3]);
    float w = fmaxf(0.0f, x2 - x1), h = fmaxf(0.0f, y2 - y1);
    float inter = w * h;
    float area_a = (a[2] - a[0]) * (a[3] - a[1]);
    float area_b = (b[2] - b[0]) * (b[3] - b[1]);
    return inter / (area_a + area_b - inter + 1e-6f);
}

static int postprocess(float *outputs[], int img_w, int img_h,
                       Detection *dets) {
    float scale = fminf((float)MODEL_SIZE / img_w, (float)MODEL_SIZE / img_h);
    float pad_w = (MODEL_SIZE - img_w * scale) / 2.0f;
    float pad_h = (MODEL_SIZE - img_h * scale) / 2.0f;

    Detection raw[TOP_K_PER_LAYER * 3 * 3]; // max detections
    int raw_count = 0;

    for (int layer = 0; layer < 3; layer++) {
        int stride = STRIDES[layer];
        int gh = MODEL_SIZE / stride, gw = MODEL_SIZE / stride;

        float *out = outputs[layer];  // NCHW: [1, 255, gh, gw]
        int ch_stride = gh * gw;      // elements per channel

        // Find top-K objectness positions
        // obj logits are at channel 4, 4+85=89, 4+170=174 for the 3 anchors
        struct { float obj; int a, gy, gx; } best[TOP_K_PER_LAYER];
        int best_n = 0;

        for (int a = 0; a < 3; a++) {
            int obj_ch = a * 85 + 4;
            float *obj_data = out + obj_ch * ch_stride;
            for (int gy = 0; gy < gh; gy++) {
                for (int gx = 0; gx < gw; gx++) {
                    float obj = sigmoid_f(obj_data[gy * gw + gx]);
                    if (obj < 0.01f) continue;

                    if (best_n < TOP_K_PER_LAYER || obj > best[0].obj) {
                        int pos = best_n < TOP_K_PER_LAYER ? best_n++ : 0;
                        // Find min
                        if (best_n >= TOP_K_PER_LAYER) {
                            int min_idx = 0;
                            for (int i = 1; i < TOP_K_PER_LAYER; i++)
                                if (best[i].obj < best[min_idx].obj)
                                    min_idx = i;
                            pos = min_idx;
                        }
                        best[pos].obj = obj;
                        best[pos].a  = a;
                        best[pos].gy = gy;
                        best[pos].gx = gx;
                    }
                }
            }
        }

        // Decode boxes for top-K positions
        for (int k = 0; k < best_n; k++) {
            int a = best[k].a, gy = best[k].gy, gx = best[k].gx;

            // Gather: [ch, gh, gw] NCHW -> channel index
            int base_ch = a * 85;
            float tx = out[(base_ch + 0) * ch_stride + gy * gw + gx];
            float ty = out[(base_ch + 1) * ch_stride + gy * gw + gx];
            float tw = out[(base_ch + 2) * ch_stride + gy * gw + gx];
            float th = out[(base_ch + 3) * ch_stride + gy * gw + gx];
            float obj = best[k].obj;

            // Decode box center
            float sx = sigmoid_f(tx) * 2.0f - 0.5f;
            float sy = sigmoid_f(ty) * 2.0f - 0.5f;
            float sw = powf(sigmoid_f(tw) * 2.0f, 2) * ANCHORS[layer][a][0];
            float sh = powf(sigmoid_f(th) * 2.0f, 2) * ANCHORS[layer][a][1];

            float bx = ((sx + gx) * stride - pad_w) / scale;
            float by = ((sy + gy) * stride - pad_h) / scale;
            float bw = sw / scale;
            float bh = sh / scale;

            // Find best class
            float best_score = 0.0f;
            int best_cls = 0;
            for (int c = 0; c < 80; c++) {
                float cls_logit = out[(base_ch + 5 + c) * ch_stride + gy * gw + gx];
                float score = obj * sigmoid_f(cls_logit);
                if (score > best_score) {
                    best_score = score;
                    best_cls = c;
                }
            }

            // Reject boxes centered in letterbox padding
            if (bx < -100 || bx > img_w + 100 || by < -100 || by > img_h + 100)
                continue;

            if (best_score > CONF_THRESH && raw_count < (int)(sizeof(raw)/sizeof(raw[0]))) {
                Detection *d = &raw[raw_count++];
                d->x1 = bx - bw / 2.0f;
                d->y1 = by - bh / 2.0f;
                d->x2 = bx + bw / 2.0f;
                d->y2 = by + bh / 2.0f;
                d->score = best_score;
                d->cls = best_cls;
            }
        }
    }

    // Sort by score
    qsort(raw, raw_count, sizeof(Detection), sort_by_score);

    // NMS per class
    int kept = 0;
    int suppressed[MAX_DETECT * 200] = {0};
    for (int i = 0; i < raw_count && kept < MAX_DETECT; i++) {
        if (suppressed[i]) continue;

        dets[kept++] = raw[i];

        float a_box[4] = {raw[i].x1, raw[i].y1, raw[i].x2, raw[i].y2};
        for (int j = i + 1; j < raw_count && kept < MAX_DETECT; j++) {
            if (raw[j].cls != raw[i].cls || suppressed[j]) continue;
            float b_box[4] = {raw[j].x1, raw[j].y1, raw[j].x2, raw[j].y2};
            if (box_iou(a_box, b_box) > NMS_THRESH)
                suppressed[j] = 1;
        }
    }

    // Clip to image bounds
    for (int i = 0; i < kept; i++) {
        dets[i].x1 = clamp_f(dets[i].x1, 0.0f, img_w - 1);
        dets[i].y1 = clamp_f(dets[i].y1, 0.0f, img_h - 1);
        dets[i].x2 = clamp_f(dets[i].x2, 0.0f, img_w - 1);
        dets[i].y2 = clamp_f(dets[i].y2, 0.0f, img_h - 1);
    }

    return kept;
}

// ── Localization ────────────────────────────────────────────────
static void compute_position(Detection *d, float *dist_m, float *angle_deg) {
    float cx = (d->x1 + d->x2) / 2.0f;
    float cy = (d->y1 + d->y2) / 2.0f;
    float pixel_h = d->y2 - d->y1;

    // Distance from pinhole model: D = f_y * H_real / h_pixel
    float ref_h = REF_HEIGHTS[d->cls];
    *dist_m = (FY * ref_h) / fmaxf(pixel_h, 1.0f);

    // Bearing angle from image center (positive = right)
    *angle_deg = atan2f(cx - CX, FX) * 180.0f / (float)M_PI;
}

// ── Main ────────────────────────────────────────────────────────
int main(void) {
    setvbuf(stderr, NULL, _IONBF, 0);
    fprintf(stderr, "=== Fast YOLO — RK3588 Max FPS ===\n");

    // Init camera
    if (find_camera() < 0) { fprintf(stderr, "No USB camera found\n"); return 1; }
    fprintf(stderr, "Camera device: %s\n", CAMERA_DEV);
    if (camera_init() < 0) return 1;
    fprintf(stderr, "Camera OK\n");

    // Init NPU
    if (npu_init() < 0) return 1;
    fprintf(stderr, "NPU ready: %d outputs\n", n_outputs);

    // Alloc decode/resize buffers
    uint8_t *bgr_buf = malloc(CAP_WIDTH * CAP_HEIGHT * 3);
    int buf_idx = 0;

    // Pre-capture first frame
    fprintf(stderr, "Grabbing first frame...\n");
    uint8_t *jpeg_data;
    size_t jpeg_len;
    camera_grab(&jpeg_data, &jpeg_len);
    fprintf(stderr, "  JPEG: %zu bytes\n", jpeg_len);
    jpeg_decode(jpeg_data, jpeg_len, bgr_buf);
    fprintf(stderr, "  Decoded\n");
    camera_release();
    fprintf(stderr, "  Released\n");
    preprocess_bgr_to_int8(bgr_buf, CAP_WIDTH, CAP_HEIGHT, input_buf[0]);
    fprintf(stderr, "  Preprocessed\n");

    rknn_input in;
    memset(&in, 0, sizeof(in));
    in.index = 0; in.buf = input_buf[0];
    in.size = MODEL_SIZE * MODEL_SIZE * 3;
    in.pass_through = 0;
    in.type = RKNN_TENSOR_INT8;
    in.fmt = RKNN_TENSOR_NHWC;
    rknn_inputs_set(npu_ctx, 1, &in);
    fprintf(stderr, "  NPU input set\n");

    rknn_output outputs[3];
    memset(outputs, 0, sizeof(outputs));
    for (int i = 0; i < n_outputs; i++) {
        outputs[i].want_float = 1;
        outputs[i].index = i;
    }

    // Async prime: first run (blocking)
    fprintf(stderr, "  Running NPU (prime)...\n");
    rknn_run(npu_ctx, NULL);
    fprintf(stderr, "  NPU run done\n");
    rknn_outputs_get(npu_ctx, n_outputs, outputs, NULL);
    fprintf(stderr, "  Outputs got\n");
    rknn_outputs_release(npu_ctx, n_outputs, outputs);
    fprintf(stderr, "  Outputs released\n");

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    fprintf(stderr, "Pipeline running...\n");

    // Reduce FPS print interval to 10 for debugging
    #define FPS_INTERVAL 10

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    int frame_idx = 0;
    double total_infer = 0;
    long total_dets = 0;

    while (running) {
        // 1. Grab next frame + decode (while NPU processes current)
        camera_grab(&jpeg_data, &jpeg_len);
        jpeg_decode(jpeg_data, jpeg_len, bgr_buf);
        camera_release();

        // 2. Preprocess NEXT frame
        int next_idx = buf_idx ^ 1;
        struct timespec pre_t0, pre_t1;
        clock_gettime(CLOCK_MONOTONIC, &pre_t0);
        preprocess_bgr_to_int8(bgr_buf, CAP_WIDTH, CAP_HEIGHT,
                               input_buf[next_idx]);
        clock_gettime(CLOCK_MONOTONIC, &pre_t1);

        // 3. Launch NPU for CURRENT frame (non-blocking)
        rknn_run_extend run_ext = {.non_block = 1};
        rknn_run(npu_ctx, &run_ext);

        // 4. DMA NEXT frame input (overlaps with NPU)
        struct timespec t_infer0, t_infer1;
        clock_gettime(CLOCK_MONOTONIC, &t_infer0);
        in.buf = input_buf[next_idx];
        rknn_inputs_set(npu_ctx, 1, &in);

        // 5. Wait for CURRENT frame, get outputs
        rknn_outputs_get(npu_ctx, n_outputs, outputs, NULL);
        clock_gettime(CLOCK_MONOTONIC, &t_infer1);
        total_infer += (t_infer1.tv_sec - t_infer0.tv_sec)
                     + (t_infer1.tv_nsec - t_infer0.tv_nsec) / 1e9;

        // 6. Copy outputs to float arrays
        float *out_floats[3];
        for (int i = 0; i < n_outputs; i++) {
            int n = out_attr[i].n_elems;
            out_floats[i] = malloc(n * sizeof(float));
            memcpy(out_floats[i], outputs[i].buf, n * sizeof(float));
        }

        rknn_outputs_release(npu_ctx, n_outputs, outputs);

        // 7. Postprocess
        Detection dets[MAX_DETECT];
        int n_dets = postprocess(out_floats, CAP_WIDTH, CAP_HEIGHT, dets);

        for (int i = 0; i < n_outputs; i++) free(out_floats[i]);

        // 8. Compute positions + output
        // Binary output format: [frame_idx(4B)][n_dets(1B)][dets...]
        fwrite(&frame_idx, 4, 1, stdout);
        uint8_t nd = (uint8_t)n_dets;
        fwrite(&nd, 1, 1, stdout);

        for (int i = 0; i < n_dets; i++) {
            float dist_m, angle_deg;
            compute_position(&dets[i], &dist_m, &angle_deg);

            // Per detection: cls(1B) x1(2B) y1(2B) x2(2B) y2(2B) conf(2B) dist(4B) angle(4B)
            uint8_t cls = (uint8_t)dets[i].cls;
            fwrite(&cls, 1, 1, stdout);
            uint16_t coords[4] = {
                (uint16_t)dets[i].x1, (uint16_t)dets[i].y1,
                (uint16_t)dets[i].x2, (uint16_t)dets[i].y2
            };
            fwrite(coords, 2, 4, stdout);
            // conf as uint16 (0-65535 maps to 0.0-1.0)
            uint16_t conf = (uint16_t)(dets[i].score * 65535.0f);
            fwrite(&conf, 2, 1, stdout);
            fwrite(&dist_m, 4, 1, stdout);
            fwrite(&angle_deg, 4, 1, stdout);
        }
        fflush(stdout);

        total_dets += n_dets;
        buf_idx = next_idx;
        frame_idx++;

        // FPS display
        if (frame_idx % FPS_INTERVAL == 0) {
            clock_gettime(CLOCK_MONOTONIC, &t1);
            double elapsed = (t1.tv_sec - t0.tv_sec)
                           + (t1.tv_nsec - t0.tv_nsec) / 1e9;
            fprintf(stderr, "[%5d] FPS:%.1f  avg_infer:%.1fms  "
                    "dets:%ld  avg_det:%.1f\n",
                    frame_idx, frame_idx / elapsed,
                    total_infer / frame_idx * 1000,
                    total_dets, (double)total_dets / frame_idx);
        }
    }

    // Cleanup
    camera_close();
    npu_close();
    free(bgr_buf);
    return 0;
}
