/* Realistic async benchmark with varying data */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "rknn_api.h"

#define W 640
#define H 640
#define C 3
#define SIZE (W*H*C)

int main() {
    FILE *fp = fopen("/tmp/yolov5s-640-640.rknn", "rb");
    fseek(fp, 0, SEEK_END);
    int sz = ftell(fp); fseek(fp, 0, SEEK_SET);
    void *mdata = malloc(sz);
    fread(mdata, 1, sz, fp); fclose(fp);

    rknn_context ctx;
    rknn_init(&ctx, mdata, sz, RKNN_FLAG_ASYNC_MASK, NULL);

    rknn_input_output_num io;
    rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));

    // Double-buffer
    int8_t *buf[2];
    buf[0] = malloc(SIZE);
    buf[1] = malloc(SIZE);

    rknn_input in;
    memset(&in, 0, sizeof(in));
    in.index = 0; in.pass_through = 0;
    in.type = RKNN_TENSOR_INT8; in.fmt = RKNN_TENSOR_NHWC;

    rknn_output out[3];
    memset(out, 0, sizeof(out));
    for (int i = 0; i < io.n_output; i++) {
        out[i].want_float = 1; out[i].index = i;
    }

    // Fill buffers with different data
    for (int i = 0; i < SIZE; i++) {
        buf[0][i] = (i * 7 + 13) & 0xFF;
        buf[1][i] = (i * 3 + 77) & 0xFF;
    }

    // Warmup
    in.buf = buf[0]; in.size = SIZE;
    rknn_inputs_set(ctx, 1, &in);
    rknn_run(ctx, NULL);
    rknn_outputs_get(ctx, io.n_output, out, NULL);
    rknn_outputs_release(ctx, io.n_output, out);

    // ====== TEST 1: Sync mode (like current Python) ======
    printf("Test 1: Sync mode\n");
    struct timespec t0, t1;
    int n = 30;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int i = 0; i < n; i++) {
        int bidx = i & 1;
        // Vary input slightly each frame
        buf[bidx][0] = (i * 31) & 0xFF;
        in.buf = buf[bidx]; in.size = SIZE;
        rknn_inputs_set(ctx, 1, &in);
        rknn_run(ctx, NULL);
        rknn_outputs_get(ctx, io.n_output, out, NULL);
        rknn_outputs_release(ctx, io.n_output, out);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double elapsed = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec)/1e9;
    printf("  Sync:  %.1fms = %.1f FPS\n", elapsed/n*1000, n/elapsed);

    // ====== TEST 2: Async pipeline mode ======
    printf("Test 2: Async pipeline mode\n");
    // Pre-set first frame
    buf[0][0] = 42;
    in.buf = buf[0]; in.size = SIZE;
    rknn_inputs_set(ctx, 1, &in);

    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int i = 0; i < n; i++) {
        int cur = i & 1;
        int nxt = (i + 1) & 1;

        // Launch NPU run (non-blocking)
        rknn_run_extend run_ext = {.non_block = 1};
        rknn_run(ctx, &run_ext);

        // While NPU runs, DMA NEXT frame's input
        buf[nxt][0] = (i * 31 + 100) & 0xFF;
        in.buf = buf[nxt]; in.size = SIZE;
        rknn_inputs_set(ctx, 1, &in);

        // Block until CURRENT frame's NPU + DMA out complete
        rknn_outputs_get(ctx, io.n_output, out, NULL);
        rknn_outputs_release(ctx, io.n_output, out);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    elapsed = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec)/1e9;
    printf("  Async: %.1fms = %.1f FPS\n", elapsed/n*1000, n/elapsed);

    free(buf[0]); free(buf[1]);
    rknn_destroy(ctx);
    free(mdata);
    return 0;
}
