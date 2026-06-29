/*
 * NPU inference server — reads raw BGR frames from stdin, outputs detections.
 * Compile on board: gcc -O2 -o /tmp/npu_server npu_server.c -lrknnrt
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include "rknn_api.h"

#define MODEL_PATH "/tmp/yolov5s-640-640.rknn"
#define IMG_W 640
#define IMG_H 640
#define IMG_CH 3
#define IMG_SIZE (IMG_W * IMG_H * IMG_CH)

static unsigned char *model_data;
static rknn_context ctx;
static rknn_input_output_num io_num;
static rknn_tensor_attr input_attrs[3];
static rknn_tensor_attr output_attrs[3];
static rknn_output outputs[3];

static int init(void) {
    FILE *f = fopen(MODEL_PATH, "rb");
    if (!f) { fprintf(stderr, "Cannot open model\n"); return -1; }
    fseek(f, 0, SEEK_END);
    int size = ftell(f);
    fseek(f, 0, SEEK_SET);
    model_data = malloc(size);
    if (!model_data) { fclose(f); return -1; }
    fread(model_data, 1, size, f);
    fclose(f);

    int ret = rknn_init(&ctx, model_data, size, 0, NULL);
    if (ret < 0) { fprintf(stderr, "rknn_init error %d\n", ret); return -1; }

    ret = rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
    if (ret < 0) return -1;

    for (int i = 0; i < io_num.n_input; i++) {
        input_attrs[i].index = i;
        ret = rknn_query(ctx, RKNN_QUERY_INPUT_ATTR, &input_attrs[i], sizeof(rknn_tensor_attr));
    }
    for (int i = 0; i < io_num.n_output; i++) {
        output_attrs[i].index = i;
        ret = rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR, &output_attrs[i], sizeof(rknn_tensor_attr));
        outputs[i].want_float = 1;
        outputs[i].is_prealloc = 0;
        outputs[i].index = i;
        outputs[i].buf = NULL;
        outputs[i].size = 0;
    }
    return 0;
}

int main(int argc, char **argv) {
    if (init() != 0) return 1;

    unsigned char *img = malloc(IMG_SIZE);
    if (!img) return 1;

    // Pre-allocate input
    rknn_input input;
    memset(&input, 0, sizeof(input));
    input.index = 0;
    input.buf = img;
    input.size = IMG_SIZE;
    input.pass_through = 0;
    input.type = RKNN_TENSOR_INT8;
    input.fmt = RKNN_TENSOR_NHWC;

    int frame_id = 0;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    while (1) {
        // Read BGR frame (HWC, uint8) from stdin
        ssize_t n = 0;
        while (n < IMG_SIZE) {
            ssize_t r = read(STDIN_FILENO, img + n, IMG_SIZE - n);
            if (r <= 0) goto done;
            n += r;
        }

        // Convert BGR uint8 to RGB int8 (q = val - 128)
        for (int i = 0; i < IMG_SIZE; i += 3) {
            unsigned char b = img[i];
            unsigned char r = img[i + 2];
            img[i] = (int8_t)((int)r - 128);
            img[i + 2] = (int8_t)((int)b - 128);
            img[i + 1] = (int8_t)((int)img[i + 1] - 128);
        }

        // Set input
        rknn_inputs_set(ctx, 1, &input);

        // Run inference
        rknn_run(ctx, NULL);

        // Get all outputs
        rknn_outputs_get(ctx, io_num.n_output, outputs, NULL);

        // Write num outputs, then each output as: n_elems (4 bytes) + float data
        int no = io_num.n_output;
        write(STDOUT_FILENO, &no, 4);
        write(STDOUT_FILENO, &frame_id, 4);
        for (int i = 0; i < no; i++) {
            uint32_t n_elems = output_attrs[i].n_elems;
            write(STDOUT_FILENO, &n_elems, 4);
            write(STDOUT_FILENO, outputs[i].buf, n_elems * sizeof(float));
        }

        rknn_outputs_release(ctx, io_num.n_output, outputs);
        frame_id++;

        if (frame_id % 100 == 0) {
            clock_gettime(CLOCK_MONOTONIC, &t1);
            double elapsed = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) / 1e9;
            fprintf(stderr, "FPS: %.1f\n", frame_id / elapsed);
        }
    }

done:
    free(img);
    rknn_destroy(ctx);
    free(model_data);
    return 0;
}
