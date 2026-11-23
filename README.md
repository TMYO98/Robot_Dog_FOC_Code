# Robot Dog FOC

Field-oriented control (FOC) firmware for one robot-dog joint: a brushless motor
driven by an STM32F042K6, with an AS5147P magnetic encoder and three phase-current
shunts. A master controller sends impedance commands over CAN (position,
velocity, stiffness, damping, feed-forward torque), using the MIT mini-cheetah
protocol.

## Hardware

| Part | Details |
|---|---|
| MCU | STM32F042K6 (Cortex-M0, 48 MHz, no FPU, 32 KB flash, 6 KB RAM) |
| Motor | RS2205 outrunner, 7 pole pairs, direct drive (no gearbox) |
| Bus | 6 V |
| Current sensing | 3 × 3 mΩ shunts + INA241A4/B4 (100 V/V), ADC IN0..IN2 (PA0..PA2) |
| Encoder | AS5147P, 14-bit, SPI1 (PA5 SCK, PB4 MISO, PB5 MOSI, CS PA4) |
| Gate signals | TIM1 CH1/2/3 (PA8/9/10) + CH1N/2N/3N (PA7, PB0, PB1) |
| CAN | PA11 RX / PA12 TX, 1 Mbit/s |

## How it works

```
             20 kHz (DMA IRQ, highest priority)          2 kHz (PendSV, lowest)            main loop
TIM1 CH4 ──► ADC scan ──► DMA ──► FocFast_Step()  ──pend──► FocControl_SlowStep()        CanProto_Poll()
(80 ticks    3 currents           currents, SPI encoder,     state machine, position/     FocControl_Background()
 before the                       Park, d/q PI, SVPWM,       velocity, impedance law      (flash writes)
 PWM peak)                        overcurrent / encoder      -> iq reference,
                                  faults                     calibration, watchdog
```

- **Fast loop**, in `foc_fast.c`, integer math only. It runs once per PWM period,
  right after the phase currents are sampled. The ADC is triggered by TIM1 CH4
  just before the PWM counter peak, so the sample is centred where all low-side
  FETs are on. The phase with the highest duty (shortest window) is ignored and
  rebuilt from the other two. The encoder is read with one pipelined SPI frame
  per period, and the angle delay is compensated using the measured speed.
- **Slow loop**, in `foc_control.c`, using floats. States: `INIT → IDLE ↔ MOTOR /
  CALIBRATING`, and `FAULT` from anywhere. In MOTOR it computes
  `τ = kp·(p_des − p) + kd·(v_des − v) + τ_ff` and turns it into an iq reference.
- **Safety**:
  - Overcurrent trip every PWM period.
  - Encoder parity and error checks.
  - CAN command timeout (100 ms).
  - Independent watchdog (~100 ms).
  - Gates driven low whenever the bridge is off, including when the debugger halts the core.
  - `Error_Handler` and `HardFault` turn the bridge off.

### Files

| File | Purpose |
|---|---|
| `Core/Inc/foc_config.h` | **Every tunable parameter**: board, motor, current loop, calibration, CAN ranges |
| `Core/Src/foc_fast.c` | 20 kHz current loop and PWM / ADC / SPI setup |
| `Core/Src/foc_control.c` | 2 kHz slow loop, state machine, impedance control, calibration |
| `Core/Src/can_protocol.c` | CAN protocol |
| `Core/Src/nv_config.c` | Calibration and CAN id kept in the last flash page (0x08007C00) |
| `Core/Src/foc_math.c` | Sine table, integer square root |
| `Core/Src/AS5147P.c` | Encoder driver, used at init |
| `single_foc.ioc` | CubeMX project (pins, clocks, peripherals) |
| `notes.md` | Design notes and bring-up checklist |

Each function has a comment explaining what it does and why.

## Building

Open the project in **STM32CubeIDE** and build. The configurations:

- **Debug**: `-Og` (≈25 KB). `-O0` does **not** fit in flash.
- **Release**: `-Os` (≈23 KB).

`foc_fast.c` and `foc_math.c` are always compiled at `-O2` (via `#pragma`),
so the 20 kHz loop keeps its timing in any configuration.

The linker script reserves the last 1 KB page for the stored config, so flash is
31 KB. If you regenerate code with CubeMX, the timing-critical settings (TIM1 CH4
trigger, TRGO, ADC edge, gate idle state) are also applied at runtime in
`FocFast_Init()`. A stale `.ioc` can't silently break them.

## CAN protocol

1 Mbit/s, standard 11-bit ids, 8-byte frames. The motor listens on its own id
(default 1) and replies to id 0 after every frame it receives.

**Command** (master → motor): `p[16] v[12] kp[12] kd[12] t_ff[12]`, big-endian
bit packing. Each field maps linearly over the ranges in `foc_config.h`:

| Field | Range | Unit |
|---|---|---|
| p | ±12.5 | rad |
| v | ±200 | rad/s |
| kp | 0 … 1 | Nm/rad |
| kd | 0 … 0.02 | Nm·s/rad |
| t_ff | ±0.02 | Nm |

The master must use the same ranges.

**Special commands**:

| Bytes | Action |
|---|---|
| `FF FF FF FF FF FF FF FC` | Enter motor mode (needs calibration; starts with zero torque) |
| `FF FF FF FF FF FF FF FD` | Exit motor mode (bridge off) |
| `FF FF FF FF FF FF FF FE` | Set current position as zero (idle only, saved to flash) |
| `FF FF FF FF FF FF FF FB` | Run calibration (idle only, motor must be free to turn) |
| `FF FF FF FF FF FF FF FA` | Clear faults |
| `FF FF FF FF FF FF id F9` | Change CAN id (idle only, saved to flash) |

**Reply** (motor → master):

| Byte | Content |
|---|---|
| 0 | motor id |
| 1–2 | position, 16 bits |
| 3, 4 high nibble | velocity, 12 bits |
| 4 low nibble, 5 | torque, 12 bits |
| 6 | state (bits 0–3: 0 INIT, 1 IDLE, 2 MOTOR, 3 CALIBRATING, 4 FAULT), bit 4 = calibrated |
| 7 | fault bits |

Fault bits: `0x01` overcurrent, `0x02` encoder, `0x04` undervoltage,
`0x08` overvoltage, `0x10` command timeout, `0x20` calibration failed,
`0x40` system (DMA / flash / init), `0x80` encoder magnet.

## Calibration

Send `FB` once per motor or after any mechanical change. It takes about 8 s, and
the motor must turn freely. In order, it:

1. Checks the current-sense sign with an open-loop voltage ramp.
2. Locks the rotor with d-axis current at two levels and measures **phase resistance**.
3. Turns the field 2 electrical revolutions to detect **direction** and **pole pairs**.
4. Sweeps back and forward while measuring the **electrical offset**. Averaging both
   directions cancels friction lag.
5. Saves the results to flash, then sends `FE` to set the joint zero.

If it fails, the reply shows fault `0x20`, and `FocFeedback_t.cal_error` says why.
For example, `CURRENT_SIGN` means you should flip `FOC_CURRENT_SIGN` in `foc_config.h`.

## Standalone demo (no CAN master)

With `FOC_DEMO_ENABLE 1` in `foc_config.h` (the current setting), the board does
the following at every power-up, on its own:

1. Calibrates (~8 s, the motor must turn freely) and saves the result.
2. Takes the current position as zero and enters motor mode.
3. Moves 10 turns in `FOC_DEMO_FIRST_DIR` at 2 turns/s, pauses 0.5 s, moves
   10 turns back, pauses, and repeats forever.

Any fault, or a CAN `FD` (exit motor mode), stops it until the next reset. CAN
status replies keep working while it runs. Set `FOC_DEMO_ENABLE 0` for normal
CAN-controlled operation.

## First run

1. Watch `g_foc_fast` in STM32CubeIDE Live Expressions. It holds the currents,
   encoder angle, position, faults and loop timing.
2. After boot, check:
   - the state reaches IDLE
   - `adc_offset[]` sits near mid-scale
   - `enc_valid = 1` and `faults = 0`
   - turning the rotor by hand moves `pos_raw`
3. While running, `isr_end_ticks_max` must stay below 2398, and
   `overrun_count` / `slow_overrun_count` must stay at 0.
4. Calibrate (`FB`), set zero (`FE`), enter motor mode (`FC`), and start with small kp/kd.

## Still to set in `foc_config.h`

- `FOC_MOTOR_KV`: your RS2205 variant (2300 assumed). It sets the torque constant.
- `FOC_MOTOR_L_H`: phase inductance. 10 µH is a deliberately low placeholder. It isn't
  published for the RS2205, so measure it: LCR meter across two phases, divide by 2.

## Limitations

- **Current range**: about ±5.5 A, limited by the sensing. The iq limit is 4 A and the
  trip is 5 A, which gives a peak torque of about 0.014 Nm.
- **Position after power-up**: the encoder is absolute over one motor turn only. The
  joint must start within ±½ turn of its zero.
- **Vbus**: sensing is off by default (`FOC_VBUS_SENSE_ENABLE`). The firmware then
  assumes 6 V and skips the under/overvoltage checks.
- **Temperature**: there is no temperature sensing.
