# robocon-motorlib

STM32G474RE firmware for testing a motor over classic CAN. It initializes the
Nucleo board, sends a motor command while the user button is held, and reads
motor feedback.

## Hardware

- Board: NUCLEO-G474RE.
- An external CAN transceiver is required between the MCU and the CAN bus.
  Connect FDCAN1 TX to the transceiver TX input (PA12), FDCAN1 RX to its RX
  output (PA11), and connect CANH/CANL to the bus. Do not connect CANH/CANL
  directly to MCU pins.
- Use a common ground, correct CANH/CANL polarity, and appropriate bus
  termination. With power off, a correctly terminated bus commonly measures
  about 60 ohms across CANH and CANL.
- CAN settings: classic CAN, 1 Mbps, standard identifiers.
- This firmware sends commands on ID `0x200` and expects feedback on ID
  `0x201`. The connected controller must use this protocol and bitrate.

## Behavior

- On startup, the green LED flashes three times.
- Hold the Nucleo user button (PC13) to request the test command. Releasing it
  sets the software command to zero. Each new button press reverses direction.
- The test command magnitude is 1000 raw units; motor commands are clamped to
  +/-16384 in `motor.c`.
- Commands are sent only while valid feedback is fresh (no older than 100 ms).
  If feedback is missing or stale, the software command is cleared and command
  transmission stops.
- The green LED is on when a command frame is successfully queued for CAN
  transmission. This does not confirm that the frame reached or was
  acknowledged by the motor controller.

The command frame is 8 bytes: the signed command is sent big-endian in bytes
0-1; bytes 2-7 are zero. Feedback bytes are decoded as encoder angle (0-1),
speed RPM (2-3), current (4-5), and temperature (6).

## Serial diagnostics

COM1 is configured for 115200 baud, 8 data bits, no parity, and 1 stop bit.
Open the Nucleo ST-Link virtual COM port in a serial monitor with those
settings. The firmware prints a status line about once per second, including
button state, direction, command, feedback count and age, CAN TX queue
statistics, and FDCAN error counters. Button presses are logged immediately.

`txq` counts messages accepted into the STM32 transmit queue; it is not a
count of successful transmissions on the bus. If feedback age keeps
increasing, or the CAN error counters rise, check the transceiver, wiring,
termination, and bitrate before changing the feedback timeout.

## Build and flash

Open this directory as an STM32CubeIDE project, select the `Debug` build
configuration, and build the project. Flash and run it using the provided
`robocon-motorlib Debug.launch` configuration or the IDE's STM32 debug action.

For initial testing, keep the motor mechanically safe (for example, lift the
wheel clear) and be ready to remove motor power.
