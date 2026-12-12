# Gripper position PID

## Signal and units

The feedback frame supplies a rotor encoder count from 0 through 8191. The
firmware unwraps successive counts into a signed, continuous rotor tick count.
The encoder has 8192 counts per rotor revolution and the gearbox is 36:1, so
the measured output-shaft angle is:

```text
output_angle_deg = unwrapped_rotor_ticks * 360 / (8192 * 36)
```

The target and measured position used by the PID are both degrees at the
gearbox output. The encoder's initial count defines the position coordinate;
the first valid reading is captured as the initial hold target. This is a
relative position coordinate, not a calibrated gripper zero.

The PID output is signed C610 current command raw counts. With the C610 scale
of ±10000 counts for ±10 A, one raw count represents 1 mA. The output is
clamped to `CURRENT_LIMIT_RAW` (default ±1200 counts, or ±1.2 A), then passed
to `CurrentController`, which applies its separate slew rate before CAN
transmission.

## Discrete PID calculation

Each control update receives the measured elapsed time `dt_seconds`. It
calculates:

```text
error_deg       = target_deg - measured_deg
integral_deg_s += error_deg * dt_seconds
derivative     = (error_deg - previous_error_deg) / dt_seconds
current_raw     = kp * error_deg
                + ki * integral_deg_s
                + kd * derivative
```

The first derivative is zero because there is no previous sample. The
integral is limited to ±`integral_limit_deg_s`; the combined current request
is limited to ±`output_limit_raw`, which defaults to the current hard limit.
The float result is rounded to the nearest integer raw count.

For the defaults (`kp=20`, `ki=0.5`, `kd=0.2`), a first 5 degree error with a
1 ms update gives `P = 20 * 5 = 100` raw counts, an integral increment of
`5 degree * 0.001 second = 0.005 degree-second` (`I = 0.5 * 0.005 = 0.0025`
raw counts), and `D = 0` on the first sample. The resulting 100.0025 count
request rounds to 100 raw counts (100 mA).

## Anti-windup and current ramp

The integral is not advanced when the stall/contact input is true. It is also
not advanced if a trial output is beyond the output clamp and the current
position error would push it farther into saturation. If error points back
toward the allowed range, integration can resume to help unwind the controller.

The stall/contact input is a heuristic: feedback speed within ±3 rotor RPM and
position error greater than 1 output degree. It helps prevent integral buildup
when a gripper is pressing against a stop, but the PID's proportional term can
still apply current (bounded by the current cap). A mechanically jammed or
stalled motor can heat even at the configured current cap, so do not use this
as a substitute for setting safe travel targets and testing at low gains.

After PID calculation, `CurrentController` moves its transmitted setpoint
toward the request at `CURRENT_RAMP_RAW_PER_S` (default 20000 raw counts/s, or
20 counts/ms). For example, moving the commanded setpoint from zero to 100 raw
counts takes at least 5 ms at that rate. This ramp is independent of PID `dt`:
PID uses the measured loop interval; the current ramp uses elapsed milliseconds.

## Tuning and assumptions

Adjust the default gains and integral limit near the top of
`Core/Src/position_control.c`. Gains use these units:

- `kp`: raw current counts per output degree
- `ki`: raw current counts per (output degree-second)
- `kd`: raw current counts times second per output degree
- `integral_limit_deg_s`: accumulated output-degree-seconds

Begin with `ki` and `kd` at zero and a low `kp`, increase proportional action
until the gripper approaches the target reliably, then add only enough `kd` to
damp overshoot. Add a small `ki` only if a persistent position error remains.
Keep the current cap low during initial tests. The example button advances the
target by 5 output degrees per press and does not know the gripper's physical
travel; ensure requested targets stay inside the mechanism's range.

Encoder unwrapping assumes successive CAN feedback samples are less than half
a rotor revolution apart. If feedback is lost long enough for the rotor to
move farther than that, the number and direction of missed turns cannot be
recovered from a single-turn encoder count alone.
