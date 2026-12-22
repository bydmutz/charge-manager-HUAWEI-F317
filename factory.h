#ifndef DM317_FACTORY_H
#define DM317_FACTORY_H
#include <stdint.h>
#include <stdbool.h>
#include "entel.h"

/* Read-only F317 calibration. Only the two inspected NOR layouts are known. */
bool f317_unit_table(uint16_t table[16]);

typedef struct {
    uint32_t begin_ms, end_ms;
    et_frame frame;
    uint16_t present[5], auxiliary[5];
} et_capture;

bool et_acquire(et_capture *capture);
bool et_measure(const uint16_t table[16], const et_capture *capture, et_reading *out);
#endif
