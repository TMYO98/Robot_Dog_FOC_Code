/*
 * AS5147P.h
 *
 * SPI driver for ams OSRAM AS5147P magnetic encoder (14-bit angle).
 * Datasheet: SPI mode 1 (CPOL=0, CPHA=1), 16-bit frames, even parity on command/data.
 *
 * Created on: Apr 11, 2026
 *      Author: CT
 */

#ifndef INC_AS5147P_H_
#define INC_AS5147P_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "spi.h"

/* The encoder CS is CS1 (PA4); CS2 (PB8) is a spare. The HAL-based functions
 * are for init and diagnostics; the 20 kHz loop (foc_fast.c) uses the
 * AS5147P_Fast* functions at the end of this file. */

/** Volatile register addresses (bits 13:0 of SPI command). */
#define AS5147P_REG_NOP       0x0000u
#define AS5147P_REG_ERRFL     0x0001u
#define AS5147P_REG_PROG      0x0003u
#define AS5147P_REG_DIAAGC    0x3FFCu
#define AS5147P_REG_MAGN      0x3FFDu
#define AS5147P_REG_ANGLEUNC  0x3FFEu
#define AS5147P_REG_ANGLECOM  0x3FFFu

/** DIAAGC bits */
#define AS5147P_DIAAGC_LF     (1u << 8)   /* offset compensation finished */
#define AS5147P_DIAAGC_COF    (1u << 9)   /* CORDIC overflow */
#define AS5147P_DIAAGC_MAGH   (1u << 10)  /* magnetic field too strong */
#define AS5147P_DIAAGC_MAGL   (1u << 11)  /* magnetic field too weak */

typedef struct
{
  SPI_HandleTypeDef *hspi;
  GPIO_TypeDef *cs_port;
  uint16_t cs_pin;
} AS5147P_Handle_t;

extern AS5147P_Handle_t AS5147P_handle_1;

void AS5147P_Init(AS5147P_Handle_t *handle, SPI_HandleTypeDef *hspi,
                  GPIO_TypeDef *cs_port, uint16_t cs_pin);

HAL_StatusTypeDef AS5147P_ReadRegister(const AS5147P_Handle_t *handle, uint16_t reg_addr,
                                       uint16_t *value_out);

HAL_StatusTypeDef AS5147P_ReadAngleUncorrected(const AS5147P_Handle_t *handle, uint16_t *angle14);
HAL_StatusTypeDef AS5147P_ReadAngleDAEC(const AS5147P_Handle_t *handle, uint16_t *angle14);

uint8_t AS5147P_DataParityOk(uint16_t raw_frame);
/** EF bit: set if the *previous* SPI command frame was bad (not necessarily this data). */
uint8_t AS5147P_ErrorFlag(uint16_t raw_frame);
uint16_t AS5147P_DataBits(uint16_t raw_frame);

/** Decoded snapshot of a single angle read, for quick bring-up/debug (e.g. Live Expressions). */
typedef struct
{
  HAL_StatusTypeDef spi_status;
  uint16_t raw_frame;
  uint16_t angle14;
  float angle_deg;
  uint8_t parity_ok;
  uint8_t error_flag;
} AS5147P_Position_t;

typedef struct
{
  int32_t pos_raw;
  uint16_t enc_angle;
  uint16_t enc_prev;
  uint8_t enc_skip;
  uint8_t enc_valid;
  uint32_t enc_errors;
} AS5147P_fast_Position_t;

/** Simple tester: reads the DAEC-compensated angle and decodes it into pos. */
HAL_StatusTypeDef AS5147P_Test_ReadPosition(const AS5147P_Handle_t *handle, AS5147P_Position_t *pos);

/* ------------------------------------------------------------------------- */
/* Fast angle read (control loop)                                            */
/* ------------------------------------------------------------------------- */
/*
 * Register-level angle read for a high-rate loop (the 20 kHz FOC interrupt).
 * Why not AS5147P_ReadAngleDAEC():
 *  - it uses two frames per read (command, then a NOP to fetch the answer);
 *  - the HAL calls cost ~10-20 us per frame on a 48 MHz Cortex-M0;
 *  - it blocks with HAL_MAX_DELAY, and the HAL handle lock is not
 *    interrupt-safe.
 *
 * The fast read sends READ ANGLECOM in every frame. The AS5147P answers each
 * frame with the data requested by the previous frame, so each answer is the
 * angle from the previous call (one loop period old): one frame per read.
 *
 * Usage:
 *   AS5147P_FastInit(h);            once, after the last HAL-based call
 *   loop:
 *     AS5147P_FastStart(h);         the frame shifts out (~2.7 us at 6 MHz)
 *     ... other work ...
 *     st = AS5147P_FastFinish(h, &angle14);
 *
 * After FastInit the SPI belongs to the fast read: don't mix in HAL calls.
 * The first answer or two after FastInit can still be leftovers from earlier
 * commands, so the caller should skip them.
 */

/** READ ANGLECOM (0x3FFF) | read bit (14) | even parity (15) = 0xFFFF. */
#define AS5147P_CMD_READ_ANGLECOM_PAR  0xFFFFu
/** Answer frame: bit 14 = error flag (the previous command was bad). */
#define AS5147P_FRAME_EF               0x4000u
/** RXNE polling limit in AS5147P_FastFinish (a 16-bit frame at 6 MHz takes ~40 loops). */
#define AS5147P_FAST_TIMEOUT_LOOPS     200u

typedef enum
{
  AS5147P_FAST_OK = 0,
  AS5147P_FAST_TIMEOUT,   /* no answer: SPI stalled or not enabled */
  AS5147P_FAST_PARITY,    /* answer failed the even-parity check */
  AS5147P_FAST_ERRFLAG    /* chip flagged an error (read ERRFL to see which) */
} AS5147P_FastStatus_t;

/* 16-bit access to the SPI data register (a 32-bit access would push two frames). */
#define AS5147P_DR16(h)  (*(volatile uint16_t *)((uintptr_t)(h)->hspi->Instance + offsetof(SPI_TypeDef, DR)))

/**
 * Hands the SPI over to the fast read: enables the peripheral (the HAL leaves
 * SPE off between transfers), drains any stale received word, and parks CS high.
 */
static inline void AS5147P_FastInit(const AS5147P_Handle_t *h, AS5147P_fast_Position_t *pos)
{
  pos->enc_skip = 2;
  pos->enc_errors = 0;
  SPI_TypeDef *const spi = h->hspi->Instance;
  spi->CR1 |= SPI_CR1_SPE;
  while (spi->SR & SPI_SR_RXNE)
  {
    (void)AS5147P_DR16(h);
  }
  h->cs_port->BSRR = h->cs_pin;
}

/**
 * Starts one frame: CS low, short wait, then write READ ANGLECOM to the data
 * register. The SPI shifts it out in hardware while the CPU does other work.
 * The AS5147P needs 350 ns from CS low to the first clock edge: the NOPs
 * plus the peripheral's own start delay cover it.
 */
__attribute__((always_inline)) static inline void AS5147P_FastStart(const AS5147P_Handle_t *h)
{
  h->cs_port->BRR = h->cs_pin;
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  __NOP(); __NOP(); __NOP(); __NOP();
  AS5147P_DR16(h) = AS5147P_CMD_READ_ANGLECOM_PAR;
}

/**
 * Finishes the frame started by AS5147P_FastStart: waits for the answer
 * (bounded, never blocks the loop forever), reads it, raises CS (the chip
 * latches the command on that edge), and checks parity and the error flag.
 * On AS5147P_FAST_OK, *angle14 holds the 14-bit angle (0..16383) requested
 * by the previous frame. Otherwise *angle14 is left unchanged.
 */
__attribute__((always_inline)) static inline AS5147P_FastStatus_t
AS5147P_FastFinish(const AS5147P_Handle_t *h, uint16_t *angle14)
{
  SPI_TypeDef *const spi = h->hspi->Instance;
  uint32_t guard = 0u;
  while (((spi->SR & SPI_SR_RXNE) == 0u) && (++guard < AS5147P_FAST_TIMEOUT_LOOPS))
  {
  }
  if ((spi->SR & SPI_SR_RXNE) == 0u)
  {
    h->cs_port->BSRR = h->cs_pin;
    return AS5147P_FAST_TIMEOUT;
  }
  const uint16_t rx = AS5147P_DR16(h);
  h->cs_port->BSRR = h->cs_pin;

  /* Even parity over all 16 bits: XOR-fold to one bit, 1 means odd. */
  uint32_t p = rx;
  p ^= p >> 8;
  p ^= p >> 4;
  p ^= p >> 2;
  p ^= p >> 1;
  if (p & 1u)
  {
    return AS5147P_FAST_PARITY;
  }
  if (rx & AS5147P_FRAME_EF)
  {
    return AS5147P_FAST_ERRFLAG;
  }
  *angle14 = (uint16_t)(rx & 0x3FFFu);
  return AS5147P_FAST_OK;
}

#endif /* INC_AS5147P_H_ */
