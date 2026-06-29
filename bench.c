/* Measure pure rknn_inputs_set + rknn_run + rknn_outputs_get timing */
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
    FILE *f = fopen("/tmp/yolov5s-640-640.rknn", "rb");
    fseek(f, 0, SEEK_END);
    int sz = ftell(f); fseek(f, 0, SEEK_SET);
    void *mdata = malloc(sz);
    fread(mdata, 1, sz, f); fclose(f);

    rknn_context ctx;
    rknn_init(&ctx, mdata, sz, 0, NULL);

    int8_t *img = malloc(SIZE);
    memset(img, 0, SIZE);

    rknn_input in;
    memset(&in, 0, sizeof(in));
    in.index = 0; in.buf = img; in.size = SIZE;
    in.pass_through = 0;
    in.type = RKNN_TENSOR_INT8; in.fmt = RKNN_TENSOR_NHWC;

    rknn_input_output_num io;
    rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));

    rknn_output out[3];
    memset(out, 0, sizeof(out));
    for (int i = 0; i < io.n_output; i++) {
        out[i].want_float = 1; out[i].index = i;
    }

    // Warmup
    for (int i = 0; i < 5; i++) {
        rknn_inputs_set(ctx, 1, &in);
        rknn_run(ctx, NULL);
        rknn_outputs_get(ctx, io.n_output, out, NULL);
        rknn_outputs_release(ctx, io.n_output, out);
    }

    // Timing
    struct timespec t0, t1;
    double t_set = 0, t_run = 0, t_get = 0;
    int n = 50;
    for (int i = 0; i < n; i++) {
        clock_gettime(CLOCK_MONOTONIC, &t0);
        rknn_inputs_set(ctx, 1, &in);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        t_set += (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec)/1e9;

        clock_gettime(CLOCK_MONOTONIC, &t0);
        rknn_run(ctx, NULL);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        t_run += (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec)/1e9;

        clock_gettime(CLOCK_MONOTONIC, &t0);
        rknn_outputs_get(ctx, io.n_output, out, NULL);
        rknn_outputs_release(ctx, io.n_output, out);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        t_get += (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec)/1e9;
    }

    printf("C timing (50 frames avg):\n");
    printf("  Set input : %.1fms\n", t_set/n*1000);
    printf("  NPU run   : %.1fms\n", t_run/n*1000);
    printf("  Get+rel   : %.1fms\n", t_get/n*1000);
    printf("  Total     : %.1fms = %.1f FPS\n",
           (t_set+t_run+t_get)/n*1000, n/(t_set+t_run+t_get));

    free(img);
    rknn_destroy(ctx);
    free(mdata);
    return 0;
}
