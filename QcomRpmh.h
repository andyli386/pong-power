/* THOR: stub for the sheng-package header PongAdsp.cpp includes.
 * Only the types PongAdsp actually uses are declared. */
#pragma once
#include <stdint.h>

typedef struct QcomRpmhResource {
    uint32_t addr;
    uint32_t value;
} QcomRpmhResource;

// PongAdsp.cpp uses these to configure LCX/LMX power domains.
// On thor the ADSP is not brought up; empty stubs suffice for compilation.
static inline void QcomRpmhWrite(const QcomRpmhResource *res, uint32_t count) {
    (void)res; (void)count;
}
