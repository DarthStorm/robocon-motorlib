# robocon-motorlib

STM32G474RE firmware for testing a RoboMaster M2006 motor with a C610 ESC.
The current active test sends a direct current command over classic CAN using
FDCAN1. It does not run position PID or current ramp logic.

## Hardware and CAN

- Board/MCU: NUCLEO-G474RE / STM32G474RE. `SystemClock_Config()` sets the
  system clock to 170 MHz using HSI and the PLL.
- FDCAN1 uses PA11 for RX and PA12 for TX, configured in
  `Core/Src/stm32g4xx_hal_msp.c`. Connect these MCU signals through an external
  CAN transceiver to the bus.
- Bus mode/rate: classic CAN, 1 Mbit/s. The FDCAN kernel clock is PCLK1 at
  170 MHz; nominal timing uses prescaler 17, segment 1 = 7, segment 2 = 2,
  and SJW = 1. That gives 10 MHz time quanta and 10 quanta per bit.
- Motor command ID: standard ID `0x200`. Feedback ID: standard ID `0x201`.
  The feedback filter routes only standard ID `0x201` to RX FIFO0.
- Frames are classic 8-byte data frames. The command is a signed value in
  payload bytes 0 and 1, most-significant byte first; the remaining bytes are
  zero.
- C610 scale: ±10000 raw counts represents ±10 A, so 1 raw count is 1 mA.

## Active bench test

`Core/Src/main.c` configures `MOTOR_TEST_COMMAND_RAW` to 1000 counts (about
1.0 A). `motor_command_direction` starts at -1 and toggles between -1 and +1
on each user-button press. The Nucleo user button on PC13 is configured for
EXTI; its callback records the press. While the button is held
(`BSP_PB_GetState()` is
`GPIO_PIN_SET`), the loop requests
`motor_command_direction * MOTOR_TEST_COMMAND_RAW`. Releasing the button calls
`stop_motor()` and sets `command_raw` to zero.

The motor setter currently clamps to `MOTOR_COMMAND_MAX_RAW` (±16384), which is
not the C610 protocol limit. The active 1000-count test command is within the
protocol range, but the code does not prevent a configured command between
10001 and 16384. Keep test commands within ±10000 raw counts.

Feedback must arrive on `0x201`; `check_motor_feedback_timeout()` treats
missing feedback or feedback older than `MOTOR_STALE_MS` (100 ms) as timed out.
The loop then clears `command_raw` and skips CAN transmission. The motor API
also clears the command when `interlock_active` is set, and the sender blocks
transmission while interlocked. However, the current loop calls
`set_motor_interlock(&motor, 0U)` every iteration, so this test does not expose
an active interlock control.

The green LED is on when a command is successfully queued to the FDCAN TX FIFO;
it turns off on queue failure or when transmission is skipped. It does not
confirm that the ESC received the frame or that the motor moved.

## Serial diagnostics

The firmware initializes board `COM1` at 115200 baud, 8 data bits, no parity,
one stop bit, and no flow control, then selects it as the BSP log port. Open
the NUCLEO board's serial console at **115200 8-N-1**. Startup prints the CAN
TX/RX IDs. A button press prints the updated direction. Once per second, the
loop prints elapsed time, button state, direction, command, feedback count and
age, motor speed/current feedback, TX queue counts/errors, last TX status, FIFO
space, bus-off state, CAN error counters, and last error code. It prints
invalid-feedback and RX-read-error counts when either is nonzero.

## Position PID and current ramp

There are currently no `position_control.c`/`.h` or
`current_control.c`/`.h` files in `Core/Src/` or `Core/Inc/`, and `Motor` has
no PID or ramp state. To restore closed-loop position control, a tester must
first add or restore those modules and their state/API, then replace the direct
raw command in `main.c` with this sequence:

1. Initialize the PID and ramp state during setup; set or step a target angle
   only after valid feedback is available.
2. Decode the 13-bit encoder count (0–8191), unwrap it across turns, and convert
   rotor motion to output-shaft angle using the M2006 gearbox ratio before
   passing measured angle and elapsed time to the PID. Current `motor.c` stores
   only the single-turn encoder count; it does not perform unwrapping or angle
   conversion.
3. Clamp the PID's signed current request to the intended test limit, feed it
   to a current ramp, and pass the ramp output to `set_motor_command()`.
4. Keep the feedback-timeout and interlock checks ahead of command transmission;
   on timeout, release, or interlock, clear the command and reset controller
   state as appropriate. Tune gradually and validate slow travel and friction
   before increasing integral action. The current setter's ±16384 clamp must
   also be corrected to stay within the ESC's ±10000 protocol range.

No PID or current ramp tuning parameters are present in the current source.

## Build and bench safety

The `.project` and `.cproject` files configure an STM32CubeIDE managed project
for the STM32G474RE with Debug and Release configurations. Import/open the
project in STM32CubeIDE, select the desired configuration, then build and flash
from the IDE. No standalone command-line build invocation is documented here.

Secure the motor and gripper before applying current. Start at a low raw value,
verify direction, and keep a ready power cutoff within reach. Watch for binding
or contact with mechanical stops, and monitor motor and ESC temperature,
especially as current increases. The 100 ms feedback timeout stops new CAN
commands, but it is not a substitute for an independent emergency cutoff or
mechanical limits.

## Relevant source layout

Headers in `Core/Inc/`:

- `main.h` — HAL/BSP includes and application declarations.
- `motor.h` — motor state, CAN API, `MOTOR_STALE_MS`, and
  `MOTOR_COMMAND_MAX_RAW`.
- `stm32g4xx_hal_conf.h`, `stm32g4xx_it.h`, `stm32g4xx_nucleo_conf.h` — HAL,
  interrupt, and Nucleo BSP configuration.

Sources in `Core/Src/`:

- `main.c` — system clock/FDCAN setup, button-controlled test, serial logging,
  and FDCAN receive callback.
- `motor.c` — command clamp/packing, feedback decoding/validation, interlock,
  and feedback timeout.
- `stm32g4xx_hal_msp.c`, `stm32g4xx_it.c` — peripheral setup and interrupt
  handlers.
- `system_stm32g4xx.c`, `syscalls.c`, `sysmem.c` — system and runtime support.
