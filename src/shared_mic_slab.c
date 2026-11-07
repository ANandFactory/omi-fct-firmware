#include "shared_mic_slab.h"

K_MEM_SLAB_DEFINE(shared_mic_slab, SHARED_MIC_BLOCK_SIZE, SHARED_MIC_BLOCK_COUNT, 4);
