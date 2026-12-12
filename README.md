# robocon-motorlib

STM32G474RE firmware for bench testing a RoboMaster M2006 motor driven by a
C610 ESC. It receives encoder/speed feedback over classic CAN, computes a
gripper position PID current request, limits and ramps that request, then sends
the motor command over FDCAN1.

## Hardware and bus setup

- Target: STM32G474RE on the NUCLEO-G474RE board.
- System clock: 170 MHz. `SystemClock_Config()` uses the 16 MHz HSI and PLL
  settings `PLLM=4`, `PLLN=85`, `PLLR=2`, with AHB/APB1/APB2 undivided.
- CAN: classic CAN on FDCAN1, nominal rate 1 Mbit/s. The FDCAN kernel clock
  selects PCLK1 (170 MHz); nominal prescaler 10, segment 1 = 14, segment 2 = 2,
  and SJW = 1. This gives a 17 MHz time-quantum clock and 17 quanta per bit.
- FDCAN1 uses PA11 as RX and PA12 as TX (configured in
  `Core/Src/stm32g4xx_hal_msp.c`).
- Motor command CAN ID: `0x200`. Feedback CAN ID: `0x201`.
- Frames use standard 11-bit IDs, classic CAN data frames, and an 8-byte
  payload. The command uses the first two bytes for the signed current value,
  most significant byte first; the remaining bytes are zero. The feedback
  filter accepts standard ID `0x201` into RX FIFO0.

`main.c` flashes the green LED three times during startup. During operation it
keeps the LED on while a motor command is successfully queued to the FDCAN TX
FIFO and turns it off when queuing fails, feedback is stale, or the interlock
is active. This indicates local queuing status, not confirmation that the ESC
received or acted on the command.

## Control path

```text
CAN feedback (0x201)
  -> motor.c: decode and unwrap encoder; update speed/current/temperature
  -> position_control.c: angle error -> capped PID current request
  -> current_control.c: hard current clamp and slew ramp
  -> motor.c: pack command (0x200)
  -> FDCAN1 TX FIFO
```

### Encoder and output angle

The feedback encoder field is 13-bit, with counts from 0 through 8191 and 8192
counts per rotor revolution. `read_motor_feedback()` compares each new count
with the prior count and adds the shortest signed delta to
`encoder_unwrapped_ticks`, producing a continuous multi-turn count across the
wrap boundary. This assumes the rotor moves less than half a revolution
between feedback samples; longer gaps make direction/turn count ambiguous.

The gearbox is treated as 36:1. `get_motor_output_angle_deg()` computes:

```text
output angle (degrees) = unwrapped rotor ticks * 360 / (8192 * 36)
```

Position targets and measured angles are in output-shaft degrees. The encoder
coordinate is relative to its initial count; firmware does not home the
gripper or establish a calibrated mechanical zero.

### PID, current cap, and ramp

`position_control.c` implements a discrete PID. With target and measured angle
in degrees and measured loop interval `dt_seconds`:

```text
error       = target - measured
integral   += error * dt_seconds
derivative  = (error - previous_error) / dt_seconds
current raw = kp * error + ki * integral + kd * derivative
```

Default gains in `Core/Src/position_control.c` are `kp = 20`, `ki = 0.5`, and
`kd = 0.2`. The first derivative sample is zero. The integral is bounded by
`PID_DEFAULT_INTEGRAL_LIMIT` (600 degree-seconds); the PID output is clamped
symmetrically to `CURRENT_LIMIT_RAW`.

The C610 command scale is ±10000 raw counts for ±10 A, so one count is 1 mA.
`CURRENT_LIMIT_RAW` in `Core/Inc/current_control.h` defaults to 1200, limiting
the request and ramped setpoint to ±1.2 A. `CURRENT_RAMP_RAW_PER_S` defaults to
20000 raw counts/s (20 counts/ms). At that rate, a ramp from zero to 1000 raw
counts (1.0 A) takes about 50 ms. The PID produces a target; the current
controller separately moves the transmitted setpoint toward that target.

Anti-windup freezes integral accumulation when the output is saturated and the
error would push it farther into saturation. It also freezes integration when
the motor is detected as stalled: reported rotor speed is within ±3 RPM while
position error exceeds 1 output degree. This is a stall heuristic, not a
hardware limit switch: proportional current may still be applied up to the
current cap while the mechanism is against a stop.

## Bench/gripper test flow

1. `setup()` configures HAL, clocks, GPIO, FDCAN, the feedback filter, user
   button and green LED, then creates the motor with command ID `0x200` and
   feedback ID `0x201`.
2. The first valid feedback reading sets the position target to the current
   measured output angle, so the initial action is to hold the startup
   position. This is not a homing procedure.
3. Each user-button press advances the target by `GRIPPER_TARGET_STEP_DEG`
   (5 output degrees in `Core/Src/main.c`). The example does not enforce a
   gripper travel range.
4. The main loop updates the PID and current ramp using elapsed HAL tick time.
   Commands are queued only while feedback is fresh and the motor interlock is
   inactive.
5. Feedback is stale if no valid frame has arrived yet or the last update is
   older than `MOTOR_STALE_MS` (100 ms). Stale feedback resets PID state,
   requests zero current, and suppresses command transmission. Activating the
   interlock likewise requests zero current and prevents transmission. The
   current ramp still applies to the zero request.

The current `main.c` test loop explicitly sets the software interlock inactive
each iteration. The interlock API and checks remain in the motor command path,
but this example does not provide a user control for activating it.

## Repository layout

| Path | Purpose |
| --- | --- |
| `Core/Src/main.c`, `Core/Inc/main.h` | Clock/peripheral initialization, test loop, button and FDCAN callbacks |
| `Core/Src/motor.c`, `Core/Inc/motor.h` | Motor state, feedback decoding/validation, encoder unwrapping, CAN command packing, safety checks |
| `Core/Src/position_control.c`, `Core/Inc/position_control.h` | Discrete position PID and tuning state |
| `Core/Src/current_control.c`, `Core/Inc/current_control.h` | Current clamp and time-based ramp |
| `Core/Src/stm32g4xx_hal_msp.c`, `Core/Src/stm32g4xx_it.c` | HAL peripheral setup and interrupt handlers |
| `Core/Inc/stm32g4xx_hal_conf.h`, `Core/Inc/stm32g4xx_it.h` | HAL configuration and interrupt declarations |
| `Core/Startup/` | STM32G474 startup code |
| `Drivers/STM32G4xx_HAL_Driver/` | STM32G4 HAL and LL drivers |
| `Drivers/CMSIS/` | CMSIS core and STM32G4 device headers |
| `Drivers/BSP/STM32G4xx_Nucleo/` | NUCLEO-G474RE board support package |
| `robocon-motorlib.ioc` | STM32CubeMX peripheral, pin, clock, and FDCAN configuration |
| `.project`, `.cproject` | STM32CubeIDE project and GNU toolchain build settings |
| `docs/position_pid.md` | Expanded PID equations, units, example calculation, and tuning notes |

## Build and bring-up notes

This repository contains STM32CubeIDE project metadata (`.project` and
`.cproject`) and the CubeMX configuration (`robocon-motorlib.ioc`). No
standalone `Makefile` or repository-specific command-line build script is
present. Open/import the project in STM32CubeIDE and use its managed project
build and flash workflow.

For first motion tests, mechanically secure the motor/gripper and keep the
current cap enabled. Start with low PID gains (typically begin with `ki` and
`kd` at zero), increase `kp` cautiously, and add integral/derivative action
only as needed. Keep targets inside the gripper's actual travel. Repeated
5-degree button steps can exceed that range, and pressing a mechanical hard
stop can heat or stress the motor even though current is capped and stall
integration is frozen. Calibrate or home the mechanism separately if an
absolute gripper angle is required.
