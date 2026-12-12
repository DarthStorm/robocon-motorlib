# robocon-motorlib

STM32G474RE firmware for a NUCLEO-G474RE bench test of a RoboMaster M2006
motor with a C610 ESC. The active control loop sends a direct constant current
command over classic CAN through FDCAN1. Position PID and current ramp modules
remain available but are bypassed by the active bench loop.

## Hardware and CAN protocol

- MCU: STM32G474RE, system clock configured to 170 MHz.
- FDCAN1: classic CAN at 1 Mbit/s. Current nominal settings are prescaler 10,
  segment 1 = 14, segment 2 = 2, SJW = 1, and PCLK1 kernel clock at 170 MHz.
- Connect FDCAN1 TX/RX (PA12/PA11) through an external CAN transceiver to the
  CAN bus.
- Motor command: standard CAN ID `0x200`. Feedback: standard CAN ID `0x201`,
  accepted into RX FIFO0.
- The command is an 8-byte classic CAN data frame. Its signed raw current is
  packed most-significant byte first into bytes 0 and 1; the other bytes are
  zero.
- C610 scale: ±10000 raw counts = ±10 A, or 1 mA per raw count. The software
  command clamp now uses this protocol range; there is no 1200-count (1.2 A)
  software cap.

## Direct bench test

The settings near the top of `Core/Src/main.c` are:

```c
#define BENCH_CURRENT_RAW       1200
#define BENCH_CURRENT_DIRECTION 1
```

`BENCH_CURRENT_RAW` is the requested magnitude; `BENCH_CURRENT_DIRECTION`
must be `+1` or `-1`. The setter clamps the signed result to ±10000 raw counts.
The Nucleo user button on PC13 is configured for EXTI. Each press toggles the
direction, and holding the button enables the command. Releasing the button
calls `stop_motor()` and immediately sets `command_raw` to zero. The button's
pressed state is read as `GPIO_PIN_SET`.

`MOTOR_STALE_MS` is 100 ms. If no valid `0x201` feedback has arrived, or the
last valid feedback is older than this timeout, the loop clears `command_raw`
and skips transmission. `set_motor_interlock()` also clears the command when
the interlock is activated, and `send_motor_command()` refuses to transmit
while it is active. The loop no longer resets the interlock inactive on every
iteration; it starts inactive from `create_motor()` and remains available to
application code.

When the button is released but feedback is fresh and the interlock is clear,
the loop can send a zero-current frame. The green LED indicates whether the
frame was queued to the FDCAN TX FIFO, not whether the ESC received it or the
motor moved.

## Re-enabling PID and current ramp

The modules are in `Core/Inc/position_control.h`,
`Core/Src/position_control.c`, `Core/Inc/current_control.h`, and
`Core/Src/current_control.c`. `Motor` contains both controller states, and
`create_motor()` initializes them. The active `main.c` loop currently does not
call the PID or ramp update functions.

To restore position control:

1. After valid encoder feedback arrives, set the initial hold angle with
   `set_motor_position_target_deg()`; adjust later targets with the same API.
2. `motor.c` unwraps the 13-bit rotor encoder (8192 counts per revolution) and
   converts it to output-shaft degrees using the 36:1 gearbox:
   `unwrapped_ticks * 360 / (8192 * 36)`. Keep this coordinate consistent for
   target and measured angle.
3. In the loop, calculate elapsed milliseconds and call
   `update_motor_position_control(&motor, elapsed_ms)`, followed by
   `update_motor_current_ramp(&motor, elapsed_ms)`. The PID result becomes the
   current-ramp target; the ramped output is stored in `command_raw` for the
   existing CAN sender.
4. Keep the held-button, `interlock_active`, and feedback-timeout checks ahead
   of transmission. On release or a safety cutoff, reset the PID as needed and
   send a zero ramp target so stored controller state cannot continue driving.

The default PID gains are in `Core/Src/position_control.c` (`kp=20`, `ki=0.5`,
`kd=0.2`). Tune cautiously: a small proportional response can fail to overcome
friction, while excess integral action at a mechanical stop can hold current
there. Stall handling currently freezes integral when feedback speed is within
±3 RPM and position error exceeds 1 degree. Check that threshold and tune gains
against the actual mechanism before relying on it.

The current ramp defaults to 20000 raw counts/s. Both the ramp module and the
PID output limit clamp to the C610 protocol range, ±10000 raw counts; no lower
software current cap is configured. Add a lower application limit if needed
for a particular bench setup.

## Serial monitor and build

`setup()` initializes Nucleo `COM1` at 115200 baud, 8 data bits, no parity, one
stop bit, and no flow control. The current `main.c` does not select a log port
or emit periodic `printf` diagnostics, so there is no runtime status text to
expect on the serial monitor.

Build and flash the STM32G474RE target from the repository's STM32CubeIDE
project. The application source does not define a standalone command-line
build invocation.

## Bench safety

Secure the motor and gripper and keep a power cutoff ready before applying
current. Start with a lower `BENCH_CURRENT_RAW`, verify the direction, and
increase cautiously. The firmware permits the full ±10 A C610 protocol range;
the current default is 1.2 A. Watch for binding and mechanical-stop contact,
and monitor motor and ESC temperature, especially at higher currents. The
feedback timeout and interlock prevent further nonzero commands but do not
replace an independent cutoff or mechanical limits.

## Relevant source files

- `Core/Inc/main.h`, `Core/Src/main.c` — HAL/BSP setup, FDCAN configuration,
  bench command and button handling.
- `Core/Inc/motor.h`, `Core/Src/motor.c` — motor state, encoder feedback,
  interlock, command clamp/packing, and timeout handling.
- `Core/Inc/current_control.h`, `Core/Src/current_control.c` — protocol-bounded
  current ramp.
- `Core/Inc/position_control.h`, `Core/Src/position_control.c` — position PID
  calculation and tuning state.
