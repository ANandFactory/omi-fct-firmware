#ifndef SHARED_MIC_SLAB_H
#define SHARED_MIC_SLAB_H

#include <zephyr/kernel.h>

#define SHARED_MIC_SAMPLE_RATE 16000
#define SHARED_MIC_SAMPLE_BITS 16
#define SHARED_MIC_CAPTURE_MS  500
#define SHARED_MIC_BLOCK_SIZE  ((SHARED_MIC_SAMPLE_BITS / 8) * (SHARED_MIC_SAMPLE_RATE * SHARED_MIC_CAPTURE_MS) / 1000)
#define SHARED_MIC_BLOCK_COUNT 7

extern struct k_mem_slab shared_mic_slab;

#endif
