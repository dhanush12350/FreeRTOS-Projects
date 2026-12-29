#include "blackbox_logger.h"
#include "hal_bsp.h"
#include <string.h>

static fc_blackbox_frame_t s_ring[FC_BLACKBOX_RING_CAPACITY];
static volatile uint32_t s_head = 0U;
static volatile uint32_t s_tail = 0U;
static uint32_t s_dropped_frames = 0U;
static uint32_t s_flash_write_offset = 0U;

void blackbox_logger_init(void)
{
    memset(s_ring, 0, sizeof(s_ring));
    s_head = 0U;
    s_tail = 0U;
    s_dropped_frames = 0U;
    s_flash_write_offset = 0U;
}

bool blackbox_logger_push(const fc_blackbox_frame_t *frame)
{
    if (frame == NULL) {
        return false;
    }

    uint32_t next_head = (s_head + 1U) % FC_BLACKBOX_RING_CAPACITY;
    if (next_head == s_tail) {
        s_dropped_frames++;
        return false;
    }

    s_ring[s_head] = *frame;
    s_head = next_head;
    return true;
}

uint32_t blackbox_logger_flush_batch(uint32_t max_frames)
{
    uint32_t flushed = 0U;
    fc_blackbox_frame_t batch[16];

    while ((s_tail != s_head) && (flushed < max_frames)) {
        uint32_t batch_count = 0U;
        while ((s_tail != s_head) && (batch_count < 16U) && (flushed < max_frames)) {
            batch[batch_count++] = s_ring[s_tail];
            s_tail = (s_tail + 1U) % FC_BLACKBOX_RING_CAPACITY;
            flushed++;
        }

        if (batch_count > 0U) {
            size_t bytes = batch_count * sizeof(fc_blackbox_frame_t);
            if (bsp_flash_write_sector(s_flash_write_offset, batch, bytes) == BSP_OK) {
                s_flash_write_offset += (uint32_t)bytes;
            }
        }
    }

    return flushed;
}

uint32_t blackbox_logger_get_dropped_count(void)
{
    return s_dropped_frames;
}
