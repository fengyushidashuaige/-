/* Test async mode: overlap input DMA + NPU compute */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include "rknn_api.h"

#define W 640
#define H 640
#define C 3
#define SIZE (W*H*C)
#define N_QUEUE 3

typedef struct { int8_t *img; } Frame;

static rknn_context ctx;
static rknn_input_output_num io;
static rknn_output out[3];
static rknn_input in;

void* capture_thread(void *arg) {
    // Simulate camera capture + preprocessing (estimate 10ms)
    Frame *frames = (Frame*)arg;
    for (int i = 0; i < 100; i++) {
        Frame *f = &frames[i % N_QUEUE];
        memset(f->img, (i % 256) - 128, SIZE); // simulate
    }
    return NULL;
}

int main() {
    // Load model
    FILE *fp = fopen("/tmp/yolov5s-640-640.rknn", "rb");
    fseek(fp, 0, SEEK_END);
    int sz = ftell(fp); fseek(fp, 0, SEEK_SET);
    void *mdata = malloc(sz);
    fread(mdata, 1, sz, fp); fclose(fp);
    rknn_init(&ctx, mdata, sz, RKNN_FLAG_ASYNC_MASK, NULL);

    rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));

    // Alloc frames
    Frame frames[N_QUEUE];
    for (int i = 0; i < N_QUEUE; i++)
        frames[i].img = malloc(SIZE);

    memset(&in, 0, sizeof(in));
    in.index = 0; in.pass_through = 0;
    in.type = RKNN_TENSOR_INT8; in.fmt = RKNN_TENSOR_NHWC;

    memset(out, 0, sizeof(out));
    for (int i = 0; i < io.n_output; i++) {
        out[i].want_float = 1; out[i].index = i;
    }

    // Warmup
    in.buf = frames[0].img; in.size = SIZE;
    rknn_inputs_set(ctx, 1, &in);
    rknn_run(ctx, NULL);
    rknn_outputs_get(ctx, io.n_output, out, NULL);
    rknn_outputs_release(ctx, io.n_output, out);

    // Benchmark: simulate pipelined capture+infer
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    int n = 50;

    // Pipeline: set input for frame 0
    in.buf = frames[0].img; in.size = SIZE;
    rknn_inputs_set(ctx, 1, &in);

    for (int i = 0; i < n; i++) {
        int cur = i % N_QUEUE;
        int nxt = (i + 1) % N_QUEUE;

        // Launch NPU run (non-blocking)
        rknn_run_extend run_ext = {.non_block = 1};
        rknn_run(ctx, &run_ext);

        // While NPU runs, prepare NEXT frame input
        // Simulate: memcpy input data (this would be from camera)
        memset(frames[nxt].img, i & 0xFF, SIZE);
        in.buf = frames[nxt].img; in.size = SIZE;

        // Set input for NEXT frame (DMA can overlap with NPU compute)
        rknn_inputs_set(ctx, 1, &in);

        // Wait for CURRENT frame to finish
        rknn_outputs_get(ctx, io.n_output, out, NULL);
        rknn_outputs_release(ctx, io.n_output, out);
    }

    clock_gettime(CLOCK_MONOTONIC, &t1);
    double elapsed = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec)/1e9;
    printf("Async pipelined: %.1fms = %.1f FPS\n", elapsed/n*1000, n/elapsed);

    for (int i = 0; i < N_QUEUE; i++) free(frames[i].img);
    rknn_destroy(ctx);
    free(mdata);
    return 0;
}
