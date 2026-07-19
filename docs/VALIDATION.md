# Validation Record

This record captures the template-level checks performed on 2026-07-13. It is
not a substitute for vehicle-specific motor direction, encoder sign or PID
tuning.

## Reproducible Build

The committed tree was exported with `git archive` into a clean directory with
no local build cache or dependency on the source project.

- SysConfig CLI 1.26.0 regenerated all outputs without differences.
- Debug build passed and produced ELF, HEX and BIN artifacts.
- Debug footprint: 84,792 bytes Flash (64.69%), 21,624 bytes SRAM (65.99%).
- MinSizeRel build passed.
- MinSizeRel footprint: 80,368 bytes Flash (61.32%), 21,624 bytes SRAM (65.99%).
- Host controller tests passed: 1/1.

## Hardware Smoke Test

Hardware: Tianmengxing MSPM0G3507 board, BMI088 on SPI1, J-Link SWD and
`/dev/ttyACM0` UART0. J-Link reported 3.28-3.30 V target reference.

- Flash programming and verify passed.
- Reset entered `IDLE`; motor command disabled and both duties remained 0.000.
- BMI088 IDs were accelerometer `0x1E` and gyroscope `0x0F`.
- Example stationary raw sample was accel `13,21,5435`, gyro `10,-1,12`.
- Gyro raw values were no longer constrained to multiples of 256.
- IMU startup reached `ready=1`, `fault=0`.
- Measured DRDY rate over 11.78 s was 399.615 Hz.
- Lost, timeout, read-error and overrun deltas were all zero.
- Static yaw changed -0.0057 degrees over 11.78 s.
- FreeRTOS reported 8 tasks and 3,024 bytes minimum free heap.
- UART0/UART1 RX overflow and hardware-overrun counters were zero; UART0 TX
  drop and pending counters were zero.

The shared onboard W25Q128 was kept deselected with `PB6/FLASH_CS` high. This
is required even though the template does not include a Flash driver.

## Remaining Vehicle Bring-Up

Lifted-wheel direction, encoder sign, line-array orientation and ground motion
tests are intentionally vehicle-specific. Execute `BRINGUP_CHECKLIST.md` before
using line or yaw closed-loop modes on a different chassis.

## 2025 E Car Bring-Up (2026-07-18)

Hardware: 2025 E car chassis, J-Link S/N 150711407, MSPM0G3507 car board,
BMI088, seven-channel line array and both drive motors. The drive wheels were
lifted for every powered test in this section.

- J-Link reported 3.301-3.338 V target reference. Flash programming and verify
  passed with `build/mspm0_car_25e.elf`.
- Reset entered `IDLE` with both motor duties at zero.
- BMI088 IDs were accelerometer `0x1E` and gyroscope `0x0F`; startup calibration
  reached `ready=1`, `stable=1`, `bias=1` and `fault=0`.
- A 59.99 s static run measured 400.174 Hz DRDY and +0.15290 degrees yaw change
  (+0.0025488 degrees/s). Lost, timeout, read-error and overrun deltas were all
  zero, with no fault samples.
- Encoder isolation passed. Rotating either wheel forward changed only its own
  logical count in the positive direction.
- Line-array mapping passed: white `0x00`, center OUT4 `0x08`/position 0,
  vehicle-left OUT1 `0x01`/position +30, and vehicle-right OUT7
  `0x40`/position -30.
- Left and right motors both moved the vehicle-forward direction for positive
  wheel commands and the reverse direction for negative commands. Encoder
  signs matched both directions.
- `motor` and `twist` composition passed: positive linear speed drove both
  wheels forward, while positive angular speed drove the left wheel backward
  and the right wheel forward.
- Manual commands expired and stopped automatically. An active `stop` returned
  the system to `IDLE`, and `estop` stopped both motors and rejected a queued
  wheel command while latched.
- Hardware testing found that clearing ESTOP could expose a mode request queued
  while the latch was active. `AppState_SetEstop(0)` now always requests
  `IDLE`; a host regression test covers the exact ESTOP/queued-MANUAL/clear
  sequence. Host tests pass 2/2 and the repaired firmware passed the same
  sequence on hardware with zero encoder movement.

The vehicle-specific button, OLED/signal, physical yaw and lifted line-control
checks are recorded below. Wheel-speed response under ground load remains the
next validation stage.

The physical board wiring was corrected during the same bring-up: the buzzer
is active-high on PA2, LED1 is PA15, and LED2 is PA22. Only LED2 is populated
on the tested board. The earlier template mapping of an active-low buzzer on
PB27 must not be used on this chassis.

The EDA project defines physical KEY1/KEY2/KEY3/KEY4 as
PA17/PB18/PA21/PA23. The copied template used the reverse logical order. A
physical KEY1 press was consequently reported as logical KEY4 (`0x00000301`),
which confirmed the mismatch. SysConfig now follows the EDA mapping.

All four keys then passed on hardware. Short presses produced KEY1
`0x00000001`, KEY2 `0x00000101`, KEY3 `0x00000201`, and KEY4 `0x00000301`.
KEY2 entered `LINE` but kept `cmd=0` and both duties zero on white/no-line.
KEY3 entered `YAW`; with its target set to the stationary current yaw, an
independent two-second sample kept both duties at zero. KEY4 short returned to
`IDLE`; a >=1 s KEY4 press produced `0x00000302` and latched `ESTOP`. Explicit
`clear` returned to `IDLE`. A KEY1 press produced the expected short PA2 buzzer
and populated PA22 LED2 indication.

A manual vehicle-yaw check found another copied-template mismatch. From an
initial -0.093 degrees, an approximately 90-degree counter-clockwise turn
reported -89.962 degrees. Chassis positive angular velocity physically turns
counter-clockwise, so the IMU sign was inconsistent with the chassis and yaw
controller convention. `CAR_BMI088_CONFIG.gyro_sign[2]` was changed from -1 to
+1 so counter-clockwise yaw is positive. This requires a post-flash physical
direction recheck before enabling yaw hold on the ground. The post-flash
recheck passed: yaw changed from -0.010 degrees to +90.019 degrees after an
approximately 90-degree counter-clockwise turn, with zero motor duty and no IMU
faults.

Lifted-wheel line-control direction also passed. With vehicle-left OUT1 active
(`0x01`, position +30), line mode commanded `v=0.180 m/s`, `w=+0.067 rad/s`,
left target 0.175 m/s and right target 0.185 m/s. With vehicle-right OUT7
active (`0x40`, position -30), it commanded `w=-0.067 rad/s`, left target
0.185 m/s and right target 0.175 m/s. Measured wheel speeds and count deltas
followed the requested direction in both cases. For the moving line-loss test,
KEY2 started line mode on center OUT4; removing the line stopped both wheels
immediately. Final telemetry remained in `LINE` with `line=0x00`, `cmd=0`,
both targets and duties zero, proving that the previous command was not held.

The J-Link was then replaced by a Horco wireless CMSIS-DAP (`ef1a:74e5`,
serial `3581740632`). `probe-rs info` identified the MSPM0G3507 debug port and
CoreSight components. `probe-rs download --preverify --verify` completed using
the current ELF, and the probe's CDC UART returned valid status frames through
`/dev/ttyCMSIS-DAP` with no UART0 errors. The probe and UART interfaces cannot
be opened concurrently on this device, so the serial terminal must be closed
before a debug/download operation. Normal `probe-rs reset` passed, and the
firmware returned to `IDLE` with IMU and UART0 diagnostics clean. An
under-reset attach reaches the TI debug port but fails during MSPM0 AP type
handling, so that optional connection mode remains a host-tool compatibility
limitation.

## Ground Speed Calibration (2026-07-19)

The latest `main` firmware was programmed and verified through the wireless
CMSIS-DAP. The control center recorded Diagnostic v1 telemetry at 10 Hz while
all motion commands remained bounded and ended with an explicit stop.

- `0.04 m/s` moved continuously but started reluctantly and was slightly
  unstable. `0.05 m/s` is the current minimum reliable ground speed.
- Three untrimmed forward runs at `0.05 m/s` for 5 s accumulated 0.6917 m on
  the left and 0.7234 m on the right. The right wheel travelled about 4.5%
  farther, and the vehicle visibly steered left in every run.
- Three reverse runs at `-0.05 m/s` for 5 s were visually usable and did not
  show a repeatable steering error. Reverse calibration therefore remains
  unchanged.
- Directional target scaling was added after twist desaturation and before the
  wheel-speed loops. It applies only when both wheels travel in the same
  direction, so reverse and in-place rotation can retain independent values.
- Forward right-wheel scales of 0.970 and 0.980 bracketed the useful range:
  0.970 produced a slight right bias, while 0.980 still produced a left bias.
  The accepted baseline is left 1.000, right 0.975 for forward motion and
  1.000/1.000 for reverse motion.
- The three final 0.975 runs accumulated 0.7104 m on the left and 0.7026 m on
  the right, an aggregate difference of about 1.1%. This is accepted as the
  low-speed baseline because individual runs varied around straight and the
  remaining error is smaller than the original repeatable bias.
- A known startup transient remains: at the same applied 0.10 duty, the right
  encoder reports motion about 100-300 ms before the left. The vehicle may
  shift left briefly and then recover. This likely reflects different forward
  breakaway thresholds and is deferred until low-speed line following shows
  whether it materially affects the competition path.

The control-center logs are stored under `e25-control-center/logs/` with the
`straight-*`, `trim097-*`, `trim098-*`, and `trim0975-*` prefixes.

## Bounded Line-Follow Entry (2026-07-19)

The ordinary line-follow path no longer starts at the earlier 0.18 m/s
template value. Its default is 0.05 m/s, and the atomic
`line,start,<speed_mps>` command accepts only 0.05-0.15 m/s before requesting
LINE mode. The selected speed is stored in application state and used by the
MCU-local line controller; line loss still disables the chassis command
immediately.

Host tests passed 4/4, the full Debug firmware built at 91,808 bytes Flash and
21,720 bytes SRAM, and wireless CMSIS-DAP programming, verification and reset
completed. After reconnect, the real vehicle remained in IDLE on white ground
with no line detected, zero targets, zero measured wheel speeds and a healthy
IMU. No line-follow motion was performed during this static verification.

## Line Following And E25 Right-Angle Finding (2026-07-19)

Subsequent bounded ground tests used `0.15 m/s` ordinary line following. Center,
vehicle-left-offset and vehicle-right-offset starts all returned to the center
line without a visible failure. Removing the line stopped the vehicle on the
first application cycle.

The first right-angle trial did not pass. It stopped after losing the line at
about 2.71 s. Immediately before loss, telemetry showed `line_bits=0x07` and
position `+20`, but the old detector required four active sensors and the
mission had no physical turn action. The normal line PID therefore generated
only about `+0.045 rad/s` and the vehicle travelled through the corner.

Software now treats stable vehicle-left OUT1-OUT3 activation as a dedicated E25
corner trigger. A pure, host-tested navigation state machine performs a
configurable encoder advance, brief stop, positive-yaw 90-degree turn and
OUT3-OUT5 line reacquisition. Normal line-loss handling is bypassed only inside
those bounded states; advance, turn, wrong-direction, search-angle and search
timeout failures stop and latch a mission fault. A vertex is counted only after
reacquisition succeeds.

The updated host suite and Address/UndefinedBehavior Sanitizer suite both pass
4/4, and the Debug firmware builds at 93,864 bytes Flash and 21,744 bytes SRAM.
The grayscale sensor detection line to wheel-axle center distance was measured
at about 70 mm, so the checked-in advance is 0.070 m. Dynamic stopping and tire
slip may still require a small correction during the single-corner test.

Commit `a703b53` was then programmed through the wireless CMSIS-DAP using
pre-verification, write verification and a normal reset. After the control
center reconnected, telemetry reported `IDLE`, ESTOP clear, no active command,
zero wheel targets and measured speeds, encoder counts `0,0`, IMU ready with no
fault, and E25 navigation `TRACK/NONE`. The diagnostic stream initially showed
no frame errors or sequence gaps. No motor command was sent during this static
post-flash regression; the corner maneuver remains dynamically unverified.

The first bounded single-corner run was recorded as
`e25-control-center/logs/e25-corner-070-r1.jsonl`. OUT1-OUT3 triggering and the
0.070 m encoder advance both completed, and the navigation reached `REACQUIRE`.
However, at the first centered OUT4 sample the yaw rate was still about
60 degrees/s. The old reacquisition behavior continued commanding
`+0.8 rad/s`, accepted the line while still rotating and returned to `TRACK`.
The line then moved through OUT5, OUT6 and OUT7 before disappearing. The mission
latched `LINE_LOST`, stopped, and retained one completed vertex. Unwrapped yaw
changed by about +111 degrees, so the chassis overshot the intended heading by
roughly 21 degrees.

The follow-up software starts braking at 75 degrees, waits at least 120 ms and
until gyro Z is below 8 degrees/s, requires stable OUT4 for 100 ms within
90 +/-10 degrees, and corrects in either direction according to line position.
Reacquisition remains bounded to 65-110 degrees and 2.5 seconds. This revision
passed the host and sanitizer suites, was committed as `e97f8a8`, and was then
programmed through the wireless CMSIS-DAP. The first download attempt found the
probe's CMSIS-DAP command stream out of sync; a USB-device reset restored normal
SWD discovery, after which download, verification and target reset completed.
Post-flash telemetry again reported `IDLE`, zero outputs, IMU healthy, encoder
counts `0,0`, centered OUT4 and navigation `TRACK/NONE`. The revised maneuver
was then retested in
`e25-control-center/logs/e25-corner-070-r2.jsonl`. It completed
`TRACK -> ADVANCE -> SETTLE -> TURN_LEFT -> REACQUIRE -> TRACK`, retained
`nav_fault=NONE`, counted exactly one vertex and did not latch a line-loss
fault. The bounded six-second CLI cleanup reported mission `ABORTED` only
because it explicitly stopped the still-running one-lap mission. Final wheel
targets, measured speeds and duties were all zero.

The second run started braking near 79 degrees, stopped rotating before line
acceptance, and returned to tracking at about 81.7 degrees. The operator saw a
smooth entry onto the outgoing straight with a slight rightward heading, which
matches the measured under-rotation. The stable-line acceptance window was
therefore tightened from 90 +/-10 degrees to 90 +/-5 degrees without changing
the verified 70 mm advance or braking parameters. A host regression now proves
that centered OUT4 at 82 degrees cannot complete the corner and must continue
left until at least 85 degrees. Host and sanitizer suites pass 4/4, the Debug
firmware builds at 94,368 bytes Flash and 21,744 bytes SRAM, and the revision
was programmed and verified through the wireless CMSIS-DAP. After reset the
control center reported `IDLE`, zero outputs, IMU healthy and navigation
`TRACK/NONE`.

The third bounded run is
`e25-control-center/logs/e25-corner-070-r3.jsonl`. The tighter window took
effect: measured from the `ADVANCE` trigger sample to the successful
`REACQUIRE -> TRACK` transition, the turn was +87.69 degrees rather than the
misleading +82.28-degree whole-log endpoint difference. Reacquisition began at
+76.43 degrees while braking, and completion occurred on centered OUT4 with
gyro Z at -0.31 degrees/s. It counted exactly one vertex, retained
`nav_fault=NONE`, and had zero line-loss transitions while in `TRACK`; the one
raw line disappearance occurred inside the intentionally line-optional corner
maneuver. The outgoing line remained on OUT4 for about 0.7 s, then moved to
OUT3 and the ordinary line controller began a positive-yaw correction before
the six-second bound issued its explicit stop. Final targets, measured speeds
and duties were zero. The operator confirmed that the third run still exited
with a visible right bias. The current parameters are therefore not accepted
for a complete-lap test yet, despite the successful line reacquisition and
fault-free machine result.

The complete-lap software path was then reviewed without moving the vehicle.
An integrated host regression now drives the actual corner detector,
navigation state machine and mission counter through four separate
`0x07 -> ADVANCE -> SETTLE -> TURN_LEFT -> REACQUIRE -> TRACK` sequences. It
proves that the detector must release on OUT4 before rearming, a held marker is
not counted twice, every vertex is counted only after successful
reacquisition, and the fourth completion emits one stop request before the
mission reaches `FINISHED` after the configured stopped-confirm interval. All
four host test executables pass. This is software evidence only; a bounded
physical full-lap test is still required.

The third-run right bias was then addressed at the control handoff rather than
by changing the accepted 70 mm geometry. A measurement correction established
that 140 mm is the two-wheel outer-to-outer envelope, while the differential
drive wheel center-to-center distance is approximately 120 mm. Kinematics now
uses 0.120 m; the former 0.140 m value overestimated the requested wheel-speed
difference for a given angular velocity by about 16.7 percent.

The revised corner controller uses OUT3 as a preview after 65 degrees and moves
directly from the coarse turn into slew-limited fine alignment, eliminating the
old coast-and-fixed-speed restart. The fine command fuses 90-degree yaw error,
gyro-Z damping and a normalized centroid of all seven line samples. It permits
only a bounded `-0.25 rad/s` reverse damping command, and accepts the outgoing
line only when the pattern is contiguous and centered, yaw is within one degree,
gyro Z is below 3 degrees/s, and all conditions remain true for 120 ms. The
seven-point observation also reports active count and span so a wide or broken
pattern cannot masquerade as a centered line.

A regression replays the decisive samples from
`e25-control-center/logs/e25-corner-070-r3.jsonl`: OUT3 now starts deceleration,
the simulated command has fallen below 0.10 rad/s at the first OUT4 sample
instead of remaining at 0.75 rad/s, and the following high-rate sample requests
bounded reverse damping. The ordinary host suite and the Address/Undefined
Behavior Sanitizer suite both pass 4/4. Debug firmware builds at 94,944 bytes
Flash and 21,760 bytes SRAM. These are software/static results only; this
revision is not accepted dynamically until a fourth bounded single-corner run
confirms the exit heading.

Commit `63e50ac` was programmed through the wireless CMSIS-DAP with pre-write
verification, post-write verification and a normal target reset. The control
center then reconnected on `/dev/ttyCMSIS-DAP` and resumed its Tailscale-visible
listener. Three consecutive read-only samples reported `IDLE`, ESTOP clear,
command disabled, zero wheel targets, zero measured wheel speeds, encoder counts
`0,0`, centered OUT4, IMU fault flags zero and E25 navigation `TRACK/NONE`.
Diagnostic frame errors remained zero; the one sequence gap was the expected
transport discontinuity across flashing/reconnection. No motion command was
sent during this static post-flash check. The fourth single-corner run remains
the next dynamic acceptance test.

The fourth bounded run is
`e25-control-center/logs/e25-corner-070-r4.jsonl`. It safely triggered one
corner and traversed `TRACK -> ADVANCE -> SETTLE -> TURN_LEFT -> REACQUIRE` with
no navigation fault. OUT3 preview worked as intended: at the `REACQUIRE` entry,
relative yaw was +72.63 degrees and the angular command then fell from 0.75 to
0.59, 0.35 and 0.14 rad/s while the line progressed through `0x06` and `0x04`.
The maneuver did not complete before the six-second external bound. It settled
at about +84.6 degrees relative yaw on `0x0C` (OUT3+OUT4), so no vertex was
counted and the CLI cleanup recorded the expected `ABORTED` mission fault.
Final targets, measured wheel speeds and duties were zero.

The failure was a drivetrain operating-point issue rather than a missed corner
or another overshoot. At the stalled pose, fused control requested about
`0.215 rad/s`, which maps through the corrected 0.120 m wheel track to only
about `-0.013/+0.013 m/s`. Both encoders remained mostly at zero while the wheel
loops slowly accumulated approximately -17.8/+14.4 percent duty. Waiting longer
for the integral to overcome in-place static friction would make completion
timing load-dependent.

The next revision therefore keeps the successful OUT3 deceleration and adds a
guarded low-speed arc for the final alignment. At or beyond 80 degrees, with a
contiguous line no farther than half the normalized array radius and gyro Z no
greater than 20 degrees/s, `REACQUIRE` commands `0.05 m/s` forward while
retaining the IMU/line angular correction. Any failed gate removes forward creep
immediately. Across the permitted `-0.25..+0.75 rad/s` angular range and 0.120 m
wheel track, this leaves both wheel targets non-negative, avoiding the observed
opposed-wheel micro-speed dead zone. A host regression replays the fourth-run
samples and proves that creep remains off during the high-rate turn, becomes
active at the stalled operating point, and drops to zero on line loss or an
outer-line pattern. Host and sanitizer suites pass 4/4; Debug firmware builds at
95,200 bytes Flash and 21,760 bytes SRAM. Dynamic acceptance remains pending.

Commit `e550dfb` was then programmed and verified through the wireless
CMSIS-DAP, followed by a normal target reset. After the control center resumed,
the first status and three consecutive watch samples reported `IDLE`, ESTOP
clear, command disabled, zero targets and measured wheel speeds, encoder counts
`0,0`, IMU fault flags zero, and navigation `TRACK/NONE`. Diagnostic errors and
sequence gaps were both zero. The unchanged `0x0C` line pattern reflects the
vehicle's stopped fourth-run pose; no movement command was issued after flashing.

The fifth bounded run is
`e25-control-center/logs/e25-corner-070-r5.jsonl`. It crossed the fourth-run
dead zone and exercised the forward creep, but ended with navigation fault
`REACQUIRE_TIMEOUT` and therefore counted no vertex. Relative to the trigger,
the vehicle reached about +95.15 degrees before the 2.5-second reacquisition
bound stopped it. Final cleanup took about 0.10 seconds, added only about 2 mm,
and left zero wheel targets, measured speeds and duties.

The log isolates a state-condition error. OUT4 remained exactly centered from
roughly +84.35 through +91.89 degrees. While yaw was inside the final
`89..91 degree` window, gyro Z fell from about 10 to 5 degrees/s but did not
reach the 3 degrees/s completion threshold. The controller kept the forward
creep active while waiting for low gyro, so it drove through the valid pose;
the line then moved to OUT4+OUT5 and OUT5. The negative fused correction slowed
the rotation but could not recover the centered pose before timeout.

The corrected sequence captures pose before confirming rest. Centered OUT4 plus
acceptable yaw now removes both linear and angular commands immediately,
regardless of the still-decaying gyro rate. If the vehicle remains centered and
within angle tolerance, low gyro starts the existing 120 ms confirmation; if
coasting takes it outside either window, fused correction resumes. Forward-creep
rate gating also gains hysteresis: it enables at or below 15 degrees/s and does
not disable for rate alone until 30 degrees/s, eliminating the fifth run's
20-degree/s command chatter while retaining a high-rate cutoff. A fifth-run
trace regression proves immediate zero-command capture at +89.28 degrees with
gyro Z still about 10 degrees/s, eventual stable completion, and correction
resume after a simulated drift outside the angle window. Host and sanitizer
suites pass 4/4; Debug firmware builds at 95,264 bytes Flash and 21,760 bytes
SRAM. Dynamic acceptance remains pending.

Commit `ec1958e` was programmed and verified through the wireless CMSIS-DAP and
the target was normally reset. After reconnect, status plus three watch samples
reported `IDLE`, ESTOP clear, command disabled, zero wheel targets and measured
speeds, encoder counts `0,0`, IMU fault flags zero, navigation `TRACK/NONE`, and
zero diagnostic errors or sequence gaps. The `0x10` line pattern records the
vehicle's stopped fifth-run pose. No post-flash motion command was issued.

The sixth bounded run is
`e25-control-center/logs/e25-corner-070-r6.jsonl`. It completed the corner in
3.638 seconds, counted exactly one vertex, returned to `TRACK`, and reported no
navigation fault or line loss while tracking. The final mission `ABORTED` fault
is the expected CLI cleanup after the seven-second single-corner bound: one
corner cannot finish a four-vertex lap. Final wheel targets, measured speeds and
duties were all zero.

The trace confirms that pose capture now happens before gyro settling. Relative
to the trigger yaw, OUT4 was centered from about +85.12 degrees. At about
+89.46 degrees, with OUT4 still centered and gyro Z still approximately
+10.69 degrees/s, the controller immediately changed both linear and angular
commands to zero. It held the captured pose while the chassis settled, then
completed reacquisition at +89.90 degrees with OUT4 centered and gyro Z about
+1.30 degrees/s. Normal `0.12 m/s` tracking resumed and retained OUT4 until the
external bound stopped the run. The operator reported that the vehicle entered
the new straight essentially straight. Machine evidence and visual observation
therefore both accept the current single-right-angle baseline; the next dynamic
step is one complete bounded counterclockwise lap rather than further tuning on
the isolated corner.

The first bounded complete-lap invocation did not move because the CLI saw a
stale terminal `ABORTED` state from the preceding single-corner run. The host
tool was corrected to require a fresh `RUNNING` or `STOPPING` acknowledgement
before treating `FINISHED` or `FAULT` as terminal. Regression tests cover both
stale-state recovery and a start that is never acknowledged.

The next complete-lap trace, `e25-full-lap-r2.jsonl`, is not calibration
evidence because the battery detached during the run. After restoring power,
`e25-full-lap-r3.jsonl` travelled about 0.86 m before the ordinary tracking
path reported `LINE_LOST`, with zero corner attempts and zero vertices. The
line migrated gradually from OUT4 through OUT3, OUT2 and OUT1 over roughly
3.4 seconds before disappearing. Wheel distances differed by only about
4.2 mm and yaw changed about -0.95 degrees; the operator independently observed
the vehicle shifting to the right on the straight. This is therefore a weak
normal-line correction problem before the corner detector, not a regression in
the accepted 90-degree handoff.

A range-checked volatile UART tuning path was then added for line Kp/Ki/Kd,
maximum line angular output, right-forward wheel target scale and E25 cruise
speed. Commands are accepted only in `IDLE` with no enabled command and both
wheel speeds below 0.01 m/s. Application is acknowledged through a new active
tuning revision and values in the extended 128-byte diagnostic payload; the PC
decoder remains compatible with the former 100-byte payload. Host and
Address/Undefined Behavior Sanitizer suites pass 4/4, Debug firmware builds at
97,656 bytes Flash and 21,816 bytes SRAM, and the control center passes 40
tests. These are software/static results only until the new image is flashed,
read back at zero output and used in a bounded straight-line tuning run.

Commit `e505a76` was then flashed and verified. After reset, the extended
telemetry streamed correctly with revision 1, compiled defaults, `IDLE`, and
zero wheel targets, speeds and duties. The first real `line_kp=0.40` command
returned the text acknowledgement `ok tune queued revision=2`, but no newer
telemetry arrived and reconnecting the CDC port did not recover it. The active
diagnostic snapshot therefore remained at revision 1 and the candidate value
was not accepted as applied.

An SWD debugger halted the still-running core and identified the current task
as `console`; the backtrace passed through `vApplicationStackOverflowHook`.
Disassembly showed that `HandleTuningSet` retained a 572-byte frame containing
the complete application snapshot while entering newlib floating-point
formatting. This exceeded the original 512-word console stack. The overflow
hook then tried to print through the UART mutex already owned by the same task,
which explains the permanent telemetry stall.

The correction adds narrow locked accessors for only active/requested tuning
and the tuning safety predicate, reducing the set handler and query frames to
124 bytes. The console stack is raised to 768 words, and the overflow hook now
records the offending task pointer, stops the chassis and disables interrupts
without calling queue- or mutex-backed diagnostics. Host and sanitizer suites
again pass 4/4; Debug firmware builds at 97,680 bytes Flash and 21,816 bytes
link-time SRAM. The corrected image still requires a flash and repeated real
set/query/defaults acknowledgement test before any motion.

Commit `1516f6e` was programmed with pre/post verification and normally reset.
The real UART/telemetry loop then completed the full static sequence: revision
1 defaults, `line_kp=0.40` at revision 2, restored defaults at revision 3,
`line_kp=0.40` at revision 4, and `line_max_w=0.80 rad/s` at revision 5. Every
CLI operation waited for and displayed the MCU-applied value. Three seconds
after the last update, telemetry remained fresh with zero frame errors, `IDLE`,
ESTOP clear, and zero wheel targets, measured speeds and duties.

With the control center temporarily disconnected, the raw `tune` terminal
command also returned all six values and matching active/requested revision 5;
a following raw `status` command proved that the console task remained alive
and all outputs were still zero. Reconnecting the control center resumed the
128-byte stream at revision 5 with no gaps. The runtime tuning interface is
therefore statically accepted on the real MCU. The volatile candidates retained
for the next bounded tracking test are `line_kp=0.40`, `line_ki=0`,
`line_kd=0.0004`, `line_max_w=0.80 rad/s`, right-forward scale `0.975`, and E25
cruise `0.12 m/s`; their dynamic line response is not yet accepted.

## 2026-07-20 BMI088 lateral-controller software candidate

Branch `feature/imu-lateral-controller` replaces the ordinary additive line
PID, fixed-heading correction and gyro damping path with one 100 Hz cascaded
lateral/Yaw-rate controller. The application publishes either a captured
ordinary-line reference or the E25 mission origin plus 90 degrees per completed
vertex. The control task combines seven-point physical offset, the measured
70 mm sensor geometry, BMI088 Yaw and gyro Z, then sends one slew-limited
angular command through the existing wheel-speed loops. Invalid line quality or
IMU state stops immediately, and command transitions reset all controller
memory.

The diagnostic payload is now 188 bytes (within a 192-byte envelope) and adds
five active tuning values plus front/predicted offset, segment/target/actual
Yaw relationship, target/actual yaw rate, confidence and final angular command.
The control center remains compatible with 100/128/132/136-byte firmware.

The first-hardware candidate is lateral gain `1.40`, lookahead `0.075 m`,
maximum heading offset `18 degrees`, heading gain `6.5 1/s`, yaw-rate feedback
`1.25`, maximum angular command `1.30 rad/s`, command slew `20 rad/s^2`, line
filter `50 ms` and gyro filter `12 ms`. The adjacent sensor-center pitch remains
an explicit `10 mm` assumption.

Five existing `0.45 m/s` offset logs were refit with centered unwrapped-Yaw
rate, discrete first-order transitions, current-sample command alignment and
MAD rejection. The per-log time constants span `0.169..0.298 s`; the combined
model is `tau=0.265 s`, `gain=1.500`, `bias=-0.119 rad/s`. All per-log and
combined OUT1/OUT1.5/OUT6.5/OUT7 replays retain the line, avoid the opposite
outer sensor and stably enter center by `0.239 m`. The broader firmware model
regression remains below about `0.261 m`. A +/-10% sensor-pitch and +/-5 mm
forward-distance sensitivity sweep has two quantized `0.333 m` cases out of
216, so physical pitch measurement is required before dynamic acceptance.

After the final dead-path cleanup, the ordinary host suite and the combined
Address/Undefined Behavior Sanitizer suite both pass 4/4. The Debug firmware
links at 101,488 bytes Flash and 22,032 bytes SRAM, the control center passes
46/46 tests, and the TypeScript/Vite production build succeeds. Re-running the
five-log report produces 24/24 passing recovery cases with a maximum stable
entry distance of `0.2385 m`.

This section records software/model evidence only: no image from this branch
has been flashed, and no vehicle movement has occurred. The first physical run
must follow `LATERAL_CONTROLLER.md` and retain the existing per-movement safety
confirmation rule.
