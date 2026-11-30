/*
 * sine_lut.h
 *
 * Fast sine / cosine for the motor control interrupt (no FPU on the M0).
 *
 * Angle format: uint16_t, 0..65535 = 0..360 degrees (one electrical turn).
 *   0     = 0 deg
 *   16384 = 90 deg
 *   32768 = 180 deg
 *   49152 = 270 deg
 *   65535 = just under 360 deg; one more wraps to 0 on its own.
 *
 * Result format: Q15, int16_t, -32767..+32767 = -1.0..+1.0.
 * To use it: (value * sin) >> 15.
 */

#ifndef INC_SINE_LUT_H_
#define INC_SINE_LUT_H_

#include <stdint.h>

#define SINE_LUT_BITS   8u
#define SINE_LUT_SIZE   (1u << SINE_LUT_BITS)   /* 256 entries, 1.40625 deg apart */

extern const int16_t sine_lut[SINE_LUT_SIZE];

/** sin(angle) in Q15. The top 8 bits of the angle pick the table entry. */
static inline int32_t sin_q15(uint16_t angle) // inline to avoid the warnings -o2 optimization
{
  return sine_lut[angle >> (16u - SINE_LUT_BITS)];
}

/** cos(angle) in Q15: cos(x) = sin(x + 90 deg). uint16 overflow wraps past 360. */
static inline int32_t cos_q15(uint16_t angle)
{
  return sin_q15((uint16_t)(angle + 16384u));
}

#endif /* INC_SINE_LUT_H_ */
