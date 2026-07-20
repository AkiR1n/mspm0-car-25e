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

## 2026-07-20 first complete-course lateral-controller run

The measured OUT1-to-OUT7 center span is `80 mm`, giving an adjacent pitch of
`13.333333 mm`. That value was applied as volatile tuning revision 2 before the
first complete-course run. The wireless CMSIS-DAP image remained healthy at
rest: `IDLE`, ESTOP clear, BMI088 ready, zero targets, speeds and duties.

A bounded one-lap E25 mission then ran counter-clockwise at `0.12 m/s` with a
45-second host limit. Corners 1 and 2 completed at approximately `88.72` and
`89.44 degrees`. Corner 3 physically entered the new straight, but the line
moved from OUT4 to OUT5 before the old exact-center condition held for 120 ms.
The MCU correctly stopped on `E25_FAULT_CORNER_NAVIGATION`; the nested reason
was `REACQUIRE_TIMEOUT`. The recorded trace is
`e25-control-center/logs/cli-e25_start-20260720-090819.jsonl`.

Straight-segment analysis found repeated saturation of the old
`+/-1.30 rad/s` angular command, peak gyro rates of about `33..38 degrees/s`
and 13, 11 and 4 strong command sign reversals across the three segments. The
second candidate therefore uses measured pitch `13.333333 mm`, heading gain
`3.0`, Yaw-rate feedback `1.50`, maximum angular command `1.20 rad/s`, maximum
heading offset `15 degrees`, and no low-speed lookahead shortening.

Corner reacquisition now accepts a stable contiguous observation on OUT3,
OUT4 or OUT5 within normalized position `+/-0.40` and theoretical turn angle
`+/-5 degrees`. This makes the corner state stop and settle when the vehicle is
already on the new straight, then hands the residual offset to the theoretical
segment-Yaw lateral controller. OUT6/OUT2 and wider patterns remain rejected.

The new hardware trace can be fitted directly in E25 TRACK state by the control
center model. Five historical high-speed logs plus this low-speed trace produce
28/28 passing replays with a worst stable center entry of `0.2925 m`; the
firmware's additional slow-response boundary remains at `0.3105 m`. Normal
host tests pass 4/4, Address/Undefined Behavior tests pass 4/4 with leak
detection disabled for the restricted runner, and control-center tests pass
46/46. The revised image still requires flashing and a second bounded complete
lap before dynamic acceptance.

## 2026-07-20 high-speed lap failure and third lateral candidate

After the low-speed one-lap pipeline passed, E25 cruise was changed only in RAM
to `0.45 m/s` and a bounded one-lap run was started from OUT4. The MCU stopped
safely after `2.38 s` with `LINE_LOST`, zero completed vertices and no corner
navigation fault. The trace is
`e25-control-center/logs/e25-full-lap-045-r1.jsonl`. It travelled about
`1.11 m`; host cleanup measured approximately `0.197 m` of post-stop coast.

The first straight was no longer the low-speed small limit cycle. Its Yaw
standard deviation was `1.89 degrees`, 90% span `5.58 degrees`, gyro RMS
`21.3 degrees/s`, and the lateral command made ten strong reversals while
repeatedly reaching `+/-1.20 rad/s`. OUT3/OUT4 transitions therefore generated
an excessively short target-heading correction at the final design speed.

The successful low-speed lap placed the four marker triggers at approximately
`0.948`, `0.973`, `0.981` and `0.979 m` of average encoder travel. The failed
high-speed run sampled `0x07` once at approximately `0.900 m`, then sampled
`0x00`; the old 20 ms confirmation did not fire. The third candidate therefore
arms single-sample `0x07` acceptance after `0.70 m` and uses a valid-line
encoder fallback at `0.90 m`. Existing start/time/distance separation and
release/rearm guards remain active, and distance alone cannot trigger after
the line is already lost.

For straight tracking, filtered observed offset now blends between a `0.220 m`
center lookahead and the `0.075 m` outer-recovery lookahead from `0.5` to `2.0`
sensor pitches. Heading, angular and slew limits are reduced only near center;
OUT1/OUT7 retain the stronger envelope. The fitted physical high-speed model
(`tau=0.136 s`, `gain=1.063`, `bias=-0.0587 rad/s`) predicts stable entry by
`0.315 m`, no line loss/opposite crossing and no command saturation. A centered
`20 degrees/s` disturbance remains below `0.75 degree`, below `0.50 rad/s` and
one command reversal. Two older asymmetric models are explicitly bounded by
`0.35 m`, and the legacy slow-response envelope by `0.36 m`.

Normal host tests pass `4/4`; control-center tests pass `47/47`. This section is
software/model evidence only. The image still requires an embedded Debug build,
flash and a centered bounded `0.45 m/s` straight test before another complete
lap is authorized.

## 2026-07-20 high-speed marker-fallback failure and bounded-search fix

The centered `0.45 m/s`, 2-second validation of the third lateral candidate
completed safely. Compared with the earlier centered high-speed run, Yaw
standard deviation fell from `2.16` to `0.54 degrees`, Yaw span from `6.99` to
`2.34 degrees`, and OUT4 occupancy rose from `38.5%` to `82.5%`. Left/right
accumulated distance differed by only `2.4 mm`. The trace is
`e25-control-center/logs/imu-lateral-central-045-r1.jsonl`.

The following bounded one-lap run is recorded in
`e25-control-center/logs/e25-full-lap-045-imu-r1.jsonl`. Straight 1 remained on
OUT4 for `95%` of its samples with a `0.275 degree` Yaw standard deviation. The
first real `0x07` marker completed a `85.88 degree` corner and entered the next
straight. On side 2, however, no marker pattern had appeared when encoder travel
reached the old `0.90 m` fallback. The line was still exactly `0x08`, yet the
fallback started a turn. The vehicle consequently rotated from about 90 to 180
degrees without finding the outgoing line and stopped on nested
`REACQUIRE_TIMEOUT`. Operator observation independently confirmed that corner 2
started early and then missed or passed the new straight.

The fallback is therefore removed. Encoder distance now only opens an approach
window at `0.70 m`, smoothly limits a faster cruise toward `0.20 m/s`, and
closes the search at `1.10 m`. A `60 ms` temporal union must cover OUT1, OUT2
and OUT3 before emitting the corner event. A central `0x08` sample at any
distance cannot trigger. Exceeding the upper bound without a marker enters
nested `MARKER_NOT_FOUND`, which stops the mission without rotating. Host tests
cover sequential three-point accumulation, accumulation timeout, the exact
`0.90 m + 0x08` regression, speed limiting and upper-bound failure.

After implementation, the firmware host suite passes `4/4`, the control-center
suite passes `47/47`, and the TypeScript/Vite production build succeeds. The
embedded Debug image links at `102504 B` Flash and `22032 B` SRAM. It was
verified, flashed through the wireless CMSIS-DAP and reset successfully. A
10-second post-flash observation remained in `IDLE` with zero wheel targets,
speeds and angular command, OUT4=`0x08`, BMI088 healthy and gyro Z near
`+/-0.1 degrees/s`. No dynamic test of this detector revision has yet run.

## 2026-07-20 bounded-search dynamic acceptance

The first `0.45 m/s` complete-course attempt with the bounded-search detector
completed three corners before a fourth-side `LINE_LOST`. Its trace is
`e25-control-center/logs/e25-full-lap-045-marker-window-r1.jsonl`. All three
marker turns completed correctly and the former side-2 premature encoder turn
did not recur. Immediately before the fourth-side fault, telemetry alternated
between `0x08` and `0x00` without traversing the outer sensors, supporting the
operator's diagnosis that the grayscale sensitivity was marginal rather than
the controller progressively steering off the line.

After the operator raised sensor sensitivity, the second bounded attempt
`e25-control-center/logs/e25-full-lap-045-marker-window-r2.jsonl` completed one
lap in `23.89 s`: mission `FINISHED`, four completed vertices, zero mission or
navigation fault and zero TRACK-state line-loss events. The four completed
turns were `85.30`, `85.06`, `85.32` and `86.48 degrees`; completion patterns
were valid contiguous two-sensor observations (`0x18`, `0x18`, `0x18`,
`0x0C`). The final automatic stop reached zero speed and duty, and volatile E25
cruise was restored to `0.12 m/s`.

The four TRACK durations were approximately `2.22`, `2.37`, `2.43` and
`2.39 s`, while the four corner maneuvers consumed `3.82`, `3.43`, `3.51` and
`3.11 s`. The current marker detector is therefore dynamically accepted, but
the roughly `13.9 s` spent in stop/advance/in-place-turn/reacquire states is now
the dominant obstacle to the `10 s` target and to smooth gimbal operation. The
next control revision should replace the full stop and in-place rotation with a
bounded rolling 90-degree trajectory before reducing the approach speed margin.

## 2026-07-20 rolling-corner software candidate

The corner navigator now has a default rolling path:
`TRACK -> ADVANCE -> TURN_LEFT -> REACQUIRE -> TRACK`. The earlier
`ADVANCE -> SETTLE -> TURN_LEFT` path remains selectable with
`rolling_turn_enable=0` for regression and emergency fallback.

The first physical candidate keeps `0.20 m/s` through the turn, uses a
`0.075 m` center radius and therefore requests approximately `2.67 rad/s`.
With the measured `0.120 m` wheel-center track, nominal left/right targets are
approximately `0.04/0.36 m/s`; neither wheel reverses. Entry angular speed is
raised over 100 ms with a `20 rad/s^2` hard limit. During reacquisition, linear
speed follows `abs(w) * radius` from `0.20 m/s` down to a `0.12 m/s` floor,
preventing the retained angular command from reversing the inner wheel. It
accepts contiguous OUT3/OUT4/OUT5 within `+/-5 degrees` and normalized position
`+/-0.40`, and requires 40 ms below `12 degrees/s` before returning to TRACK.
E25 straight speed then rises through a `1.20 m/s^2` profile instead of stepping
directly from `0.12` to `0.45 m/s`.

Turn speed, radius and exit speed are exposed as volatile fields
`e25_turn_speed`, `e25_turn_radius` and `e25_exit_speed`. Firmware and control
center reject exit speed above turn speed and a nominal angular rate above
`3.40 rad/s`. Diagnostic telemetry is 200 bytes inside a 208-byte envelope;
the control center retains compatibility with the previous 188-byte payload and
all earlier versions.

Firmware host tests pass 4/4, including the retained stop-turn sequence,
rolling entry/exit, positive inner-wheel target and invalid-geometry rejection.
The embedded Debug image links at 103,928 bytes Flash and 22,056 bytes SRAM.
The control center passes 48/48 tests and its TypeScript/Vite production build
succeeds.

The image was then verified, flashed and reset through the wireless CMSIS-DAP.
Because the running control center still held the previous 192-byte decoder, it
was restarted with its original PC-direct arguments before reconnecting the car.
Fresh 200-byte telemetry reported `IDLE`, ESTOP clear, zero command, zero wheel
targets/speeds, reset encoder counts, healthy BMI088 and zero diagnostic frame
errors or sequence gaps. Runtime tuning revision 1 reported turn speed
`0.20 m/s`, radius `0.075 m` and exit speed `0.12 m/s`. Five subsequent samples
remained stationary with gyro Z within approximately `+/-0.1 degrees/s`.

No dynamic rolling turn has run yet. The first motion must be one bounded
counter-clockwise corner, not a full lap.

## 2026-07-20 rolling-corner R1 and predictive braking

The first bounded rolling-corner run is recorded in
`e25-control-center/logs/e25-rolling-corner-045-r1.jsonl`. E25 cruise was
temporarily set to `0.45 m/s`; the marker triggered normally at Yaw
`+3.42 degrees`, and the rolling command reached `0.20 m/s` and
`2.67 rad/s` with positive nominal wheel targets `0.04/0.351 m/s`.

The first implementation waited for OUT3/fallback braking and entered
`REACQUIRE` at `+77.27 degrees` while gyro Z was already
`+159.73 degrees/s`. Peak gyro Z reached `+163.72 degrees/s`. The angular
command then fell from `2.67` to `0.03 rad/s` over roughly 220 ms, but measured
yaw rate still remained `+84.71 degrees/s`; the vehicle reached
`+112.61 degrees` and latched nested `REACQUIRE_ANGLE`. Mission fault was
`CORNER_NAVIGATION`, no vertex was counted, and host cleanup stopped in
`0.304 s` with approximately `0.0113 m` coast. Final wheel speed and duty were
zero. The volatile cruise value was restored to `0.12 m/s` immediately after
analysis.

The failure is yaw-inertia overshoot rather than marker, line-loss or protocol
failure. Rolling `TURN_LEFT` now predicts stop progress using:

```text
predicted = progress
          + gyro_z * 0.150 s
          + gyro_z_rad_s^2 / (2 * 12 rad/s^2)
```

The state enters `REACQUIRE` when this prediction reaches the 85-degree
target-minus-tolerance boundary. The physical R1 trace is a host regression:
`35.5 degrees / 156 degrees/s` remains in `TURN_LEFT`, while
`43.7 degrees / 164 degrees/s` must begin predictive braking even without an
OUT3 preview. The reacquisition guard was widened from `60..110` to
`35..115 degrees` to admit the earlier controlled handoff without removing the
bounded-angle fault.

Firmware tests pass 4/4 and the Debug image links at 104,144 bytes Flash and
22,056 bytes SRAM. The predictive image was flashed and reset. Fresh telemetry
reported `IDLE`, OUT4, zero command/targets/speeds/counts, healthy BMI088,
default `0.12 m/s` cruise and zero frame errors or sequence gaps. No second
dynamic run has occurred yet.

## 2026-07-20 rolling-corner R2 acceptance

The predictive image was tested on the same bounded counter-clockwise corner in
`e25-control-center/logs/e25-rolling-corner-045-r2.jsonl`. Cruise was again
changed only in RAM to `0.45 m/s` and restored to `0.12 m/s` immediately after
the run.

Prediction transferred `TURN_LEFT -> REACQUIRE` at `+51.88 degrees`, compared
with R1's late `+77.27 degrees`. Entry gyro Z was `+144.71 degrees/s` and peak
gyro Z was `+155.50 degrees/s`. Reacquisition completed without fault after
`1.110 s` at `+85.39 degrees`, contiguous OUT3 (`0x04`) and
`+2.17 degrees/s`; the vertex count advanced to one. The theoretical segment
Yaw line controller then brought the vehicle to approximately `+91 degrees`
while continuing the new straight. No TRACK-state line loss or navigation fault
occurred.

The 5-second host bound subsequently issued the expected explicit stop, which
appears as mission `ABORTED` rather than an MCU control failure. The final log
sample still measured approximately `0.028 m/s` after the one-second capture
window, but a fresh status check reported `IDLE`, zero target, zero wheel speed
and zero duty. The log analyzer therefore marks this host stop as incomplete;
active final-stop behavior remains a separate mission-completion task.

R2 dynamically accepts predictive braking for a single corner. Operator visual
confirmation of path smoothness and inner/outer trajectory is still required
before a complete-lap run.

## 2026-07-20 high-speed preturn candidate

The accepted `0.65 m/s` full-lap trace still showed a repeatable lateral
handoff offset: corners 2 and 3 completed near the requested yaw but reacquired
the outgoing line on OUT1+OUT2 (`0x03`). This identifies late curvature buildup
before the formal OUT1-OUT3 marker, rather than a 90-degree heading error.

The candidate adds navigation state value 6, `PRETURN`, without renumbering the
existing telemetry states. Inside the encoder-bounded corner window, accumulated
OUT1+OUT2 starts a slew-limited `0.80 rad/s` left arc. The formal corner trigger,
turn-yaw reference and lap accounting remain gated by complete accumulated
OUT1+OUT2+OUT3 (`0x07`). If OUT3 does not arrive inside the existing 60 ms
window, the detector clears the partial marker and navigation returns to normal
line tracking.

Host coverage verifies the partial-marker entry, timeout cancellation, formal
marker handoff, unchanged trigger pose, and positive target speed on both
wheels. Firmware tests pass 4/4; the Debug image links at 104,528 bytes Flash
and 22,056 bytes SRAM. Control-center tests pass 51/51 and the frontend
production build accepts the new state label. The image was flashed, verified
and reset through the wireless CMSIS-DAP. Fresh telemetry remained in `IDLE`
with ESTOP clear, zero commands, zero wheel targets/speeds and encoder counts,
healthy BMI088, `TRACK/NONE`, and zero diagnostic decode errors. Volatile
tuning was restored to cruise/turn/radius/exit values
`0.12/0.20/0.075/0.12`. Dynamic acceptance is pending a same-parameter
`0.65 m/s` full-lap run.

The dynamic run is recorded in
`e25-control-center/logs/logse25-full-lap-fast-065-preturn-r1jsonl.jsonl`.
It did not provide a useful early-turn interval: the physical marker arrived as
OUT3 followed by OUT2+OUT3, with OUT1 completing the formal `0x07` last. The
OUT1+OUT2 preturn condition was therefore simultaneous with, or too close to,
the formal event to establish curvature. The vehicle entered the first corner
with approximately `20.0 mm` front offset and `6.39 degrees` maximum heading
error, then turned `89.90 degrees` but never observed the outgoing line. It
stopped safely on `REACQUIRE_TIMEOUT`; no vertex was counted. This candidate is
rejected and the PRETURN state has been removed.

## 2026-07-20 encoder-only final approach candidate

The accepted rolling-corner state machine is restored unchanged. Encoder
distance now affects only longitudinal speed: the existing `0.70..0.90 m`
smooth reduction reaches `0.30 m/s`, then a second `0.90..0.93 m` smooth ramp
reaches the current runtime rolling-turn speed. At the intended high-speed test
settings this is `0.25 m/s`. Line control retains sole ownership of angular
command until complete accumulated OUT1-OUT3 (`0x07`) formally starts the
rolling turn. The second-stage target is copied from runtime tuning whenever E25
is armed, so safe defaults and test settings remain consistent.

Host tests pass 4/4 and the Debug image links at 104,360 bytes Flash and
22,056 bytes SRAM. Control-center tests pass 51/51 and the frontend production
build passes after removal of the PRETURN label. The image was flashed,
verified and reset through the wireless CMSIS-DAP. Fresh telemetry remained in
`IDLE`, with ESTOP clear, zero commands/targets/speeds/counts, healthy BMI088,
`TRACK/NONE` and zero decoder errors. Runtime tuning is at the safe defaults
`0.12/0.20/0.075/0.12`. Dynamic acceptance remains pending.

The first dynamic run is recorded in
`e25-control-center/logs/e25-full-lap-fast-065-two-stage-r1.jsonl`. It began
from stable OUT4 (`0x08`) at `0.65 m/s`. The final encoder speed ramp worked as
designed: command speed fell through `0.300`, `0.287` and `0.251 m/s` before
the formal marker, then entered the unchanged rolling turn at `0.25 m/s`.

The corner did not complete. Predictive braking transferred to `REACQUIRE` at
`+49.79 degrees / +143.80 degrees/s`; peak gyro Z was
`+147.06 degrees/s`. The outgoing line was not absent: the array swept through
`0x01 -> 0x03 -> 0x06 -> 0x0C` while yaw progressed from roughly 75 to
101 degrees. At the 85..95-degree acceptance interval gyro Z remained far
above the 12-degree/s completion threshold, so navigation could not hand off.
Yaw reached `+103.09 degrees`, the line moved across the remaining right-side
sensors and was lost, and `REACQUIRE_TIMEOUT` stopped the vehicle. No vertex
was counted. Stop response was `0.303 s` with `0.0184 m` coast. Safe runtime
tuning was restored after the run.

The follow-up software candidate calibrates braking to that physical trace.
The predicted drivetrain response is raised from `0.150` to `0.250 s`, while
the REACQUIRE angular-command slew limit rises from `12` to `20 rad/s^2` so the
earlier handoff also removes commanded curvature faster. With the revised
model, the recorded `+35.60 degrees / +136.0 degrees/s` point remains in
`TURN_LEFT`, while `+42.69 degrees / +137.4 degrees/s` enters `REACQUIRE`;
the old model did not enter until approximately 50 degrees. Both points are now
host regressions. Encoder speed staging and the `0x07` marker logic are
unchanged.

Firmware tests pass 4/4 and the Debug image links at 104,360 bytes Flash and
22,056 bytes SRAM. The image was flashed, verified and reset through the
wireless CMSIS-DAP. Fresh telemetry remained on stable OUT4 (`0x08`) in
`IDLE/TRACK`, with ESTOP clear, zero commands/targets/speeds/counts, healthy
BMI088 and zero decoder errors. Runtime tuning remains at safe defaults.
Dynamic validation is pending.

For the new-power-supply comparison, the firmware was returned to the last
successful `0.65 m/s` full-lap behavior: the second `0.90..0.93 m` approach
stage is disabled, rolling brake response is `0.150 s`, and REACQUIRE slew is
`12 rad/s^2`. The later experiment remains implemented but inactive so the
power supply is the only intended test variable.

The original-battery comparison subsequently completed all four corners in
`10.68 s` with no fault, reproducing the historical `10.66 s` baseline. The
experimental second approach stage and earlier predictive braking were then
re-enabled for a valid same-battery comparison.

The valid optimized comparison is recorded in
`e25-control-center/logs/e25-full-lap-original-battery-optimized-brake-065-r1.jsonl`.
It completed all four corners without a fault, but CLI completion increased
from `10.68 s` to `12.21 s`. Corner durations rose from `0.81..0.91 s` to
`1.32..1.42 s`. REACQUIRE began at `28.75..37.26 degrees` instead of the
baseline `37.25..42.15 degrees`, and all four corners handed off at only
`85.52..85.86 degrees`. Line handoff became more consistent (`0x04`, then
three `0x06` samples), while stop response and coast improved to `0.406 s`
and `0.0285 m`. The `0.250 s` brake-response candidate is therefore safe and
spatially more repeatable, but too conservative for the ten-second target.

The next isolated candidate restores the validated single-stage approach and
the original `12 rad/s^2` REACQUIRE slew, changing only rolling brake response
from `0.150 s` to `0.180 s`. The two-stage distance limit remains implemented
but disabled. This is intended to separate angular overshoot correction from
the previous candidate's longitudinal slowdown.

The isolated `0.180 s` run is recorded in
`e25-control-center/logs/e25-full-lap-original-battery-brake0180-065-r1.jsonl`.
It completed four corners without a fault in `11.41 s`. REACQUIRE entry was
`28.62..37.22 degrees`, corner duration was `1.11..1.21 s`, and every handoff
occurred at the lower angular-tolerance boundary (`85.22..85.80 degrees`).
Thus the added `0.030 s` response advances the predicted stop by roughly
`5..6 degrees` at the measured `179..198 degrees/s`; `0.180 s` remains too
early even without the second approach stage.

The first `0.70 m/s` run with the `0.180 s` candidate is recorded in
`e25-control-center/logs/e25-full-lap-original-battery-brake0180-070-r1.jsonl`.
The first two corners completed in `0.709 s` and `0.921 s`, but the mission
then stopped with `LINE_LOST`. The second corner handed off at `85.43 degrees`
on `0x04`; the following straight remained on `0x04/0x0C`. Because the corner
detector currently requires all bits in its OUT1..OUT3 mask to clear for
`50 ms` before rearming, it stayed disarmed. The third marker was visibly
sampled as `0x0F` but could not trigger a corner, after which the line was
lost. Before any further speed increase, rearming must be based on release of
the complete marker pattern rather than requiring every marker-side sensor to
be inactive.

The rearm defect is fixed by holding the detector disarmed only while the
complete `0x07` marker pattern remains present. Partial patterns such as
`0x04`, `0x06` and `0x0C` now start/continue the `50 ms` release interval.
A regression also verifies that a broad `0x1F` marker still holds the detector
disarmed even though it exceeds `max_active_sensors`, then `0x04 -> 0x0C`
rearms it and a later `0x0F` can emit the next event. Host tests pass 4/4;
the rebuilt image uses 104,400 bytes Flash and 22,056 bytes SRAM and has been
flashed for dynamic validation.

The first `0.65 m/s` dynamic rearm validation is recorded in
`e25-control-center/logs/e25-full-lap-rearm-fix-brake0180-065-r1.jsonl`.
The detector successfully rearmed after the first biased `0x03` handoff and
the second marker (`0x1F -> 0x0F`) entered `ADVANCE`, confirming the repair on
hardware. The run did not complete: after the second turn reached
`89.28 degrees`, the array remained `0x00` throughout the 2.5-second
REACQUIRE window and navigation stopped with `REACQUIRE_TIMEOUT`. This is a
separate spatial reacquisition failure; the rearm change remains valid.

The same `0.65 m/s` setup was repeated in
`e25-control-center/logs/e25-full-lap-rearm-fix-brake0180-065-r2.jsonl` and
completed all four corners without a fault in `11.55 s`. All four handoffs
were biased (`0x04` or `0x0C`), yet every following marker triggered, directly
validating the new rearm rule under the condition that previously caused the
third marker to be ignored. The earlier all-zero REACQUIRE failure did not
repeat and is currently treated as trajectory variability.

With the same repaired detector, the subsequent `0.70 m/s` run in
`e25-control-center/logs/e25-full-lap-rearm-fix-brake0180-070-r2.jsonl`
completed all four corners without a fault in `11.15 s`. This is only
`0.40 s` faster than the `0.65 m/s` repeat because the four corner maneuvers
still consumed about `4.59 s`; corner 2 alone took `1.55 s`. Corners 2..4
handed off on `0x03`, showing that higher straight speed increased the
post-turn lateral bias even though the detector now rearmed correctly. The
next speed gain should target corner/reacquisition time rather than increasing
cruise speed alone.

To address the visually slight under-turn without changing marker recognition,
the next candidate tightened the rolling-turn completion tolerance from
`+/-5` to `+/-3 degrees` and enabled a mild encoder-distance final approach:
from `0.90 m` after the previous vertex, the speed target ramps over `0.03 m`
to `0.28 m/s`. The final-approach target is now independent of the runtime
rolling-turn speed. Host tests pass 4/4 and the image links at 104,376 bytes
Flash and 22,056 bytes SRAM.

The `0.70 m/s` dynamic run is recorded in
`e25-control-center/logs/e25-full-lap-rearm-fix-brake0180-tol3-final028-070-r1.jsonl`.
It completed all four corners without a fault in `12.64 s`. Completion angles
were `87.51`, `90.83`, `87.27` and `87.24 degrees`, raising the mean from the
previous run's `87.09` to `88.21 degrees` and removing the repeatable
`85.5-degree` handoffs. However, total corner time increased from about
`4.59 s` to `6.21 s`; completion patterns were `0x0C`, `0x03`, `0x0C`,
`0x0C`. Stop response was `0.489 s` with `44.4 mm` coast. The angular target
is improved, but this combined candidate is slower and requires visual
assessment before choosing whether to retain the distance-based slowdown.

After visual feedback that the normal straight could be faster, the entry
placement should begin earlier, and the completed turn needed about one more
degree, the next candidate raised the test cruise speed to `0.75 m/s` and
reshaped the encoder-distance profile. The first ramp now starts at `0.65 m`,
reaches `0.35 m/s` at `0.90 m`, then reaches `0.30 m/s` at `0.96 m`. The turn
target is `91 degrees` with the existing `+/-3-degree` tolerance. This keeps
marker recognition independent of steering and accepts completion only in the
`88..94-degree` range.

The run is recorded in
`e25-control-center/logs/e25-full-lap-staged035-final030-turn91-075-r1.jsonl`.
It completed all four corners without a fault in `10.76 s`. Corner completion
angles were `88.28`, `88.03`, `89.10` and `88.43 degrees` (mean `88.46`), and
the handoff patterns were `0x0C`, `0x08`, `0x10`, `0x0C`. Thus no corner
returned the earlier OUT1+OUT2 `0x03` placement. Total corner time fell to
`4.55 s`, slightly below the `4.59 s` of the less accurate `0.70 m/s`
baseline and far below the previous combined candidate's `6.21 s`. Stop
response was `0.305 s` with `21.7 mm` coast. This is the best balanced
speed/angle/placement candidate so far and should be repeated before further
parameter changes.

The first four-lap repeat attempt is recorded in
`e25-control-center/logs/e25-four-laps-staged035-final030-turn91-075-r1.jsonl`.
It stopped safely before the first corner after `1.86 s` and approximately
`1.10 m`, with mission `LINE_LOST` and no navigation fault. The last marker
sample was `0x1F`, immediately followed by `0x00`. Because the detector's
`max_active_sensors=4` rejects the five-active-sensor `0x1F` sample, no corner
event was emitted. The successful preceding lap had traversed an acceptable
four-sensor marker pattern. Before another multi-lap repeat, either sensor
sensitivity/alignment must reproduce that narrower pattern or the detector
must explicitly accept a five-sensor contiguous marker inside the encoder
search window while continuing to reject six/seven-sensor broad patterns.

The detector now accepts only contiguous patterns up to five active sensors.
This admits the observed `0x1F` marker in the encoder search window while
rejecting `0x3F`, `0x7F`, and non-contiguous five-sensor patterns. A dedicated
host regression covers all four cases. Host tests pass 4/4 and the rebuilt
image uses 104,432 bytes Flash and 22,056 bytes SRAM.

The four-lap validation is recorded in
`e25-control-center/logs/e25-four-laps-five-sensor-marker-staged035-final030-turn91-075-r1.jsonl`.
The five-sensor marker fix worked: three full laps and twelve corners completed
without a missed marker. Lap completion times were approximately `10.40`,
`10.12`, and `9.61 s`. The thirteenth marker also started a turn, but the new
line was never reacquired; navigation stopped safely with `REACQUIRE_TIMEOUT`
after reaching `90.55 degrees`.

The twelve completed turns averaged `88.55 degrees`, and trigger headings
remained close to the four theoretical segment directions, so the failure is
not explained by accumulating yaw drift or progressively smaller turns.
Instead, completion placement moved consistently outward: lap 1 was mostly
`0x08/0x0C`, lap 2 moved to `0x04/0x0C`, and every lap-3 handoff was `0x03`.
The configured `75 mm` rolling radius exceeds the measured `70 mm` sensor-to-
axle offset by `5 mm`; the resulting same-direction displacement per left turn
matches the observed multi-lap accumulation. The next isolated candidate
should use a `70 mm` rolling radius before tightening angle or line thresholds.

The isolated radius candidate kept the rolling angular rate near the baseline:
because `0.25 / 0.070` would exceed the configured `3.40 rad/s` limit, runtime
tuning used `0.233 m/s / 0.070 m = 3.33 rad/s`, matching the original
`0.25 / 0.075 = 3.33 rad/s`. The four-lap run is recorded in
`e25-control-center/logs/e25-four-laps-five-sensor-marker-staged035-final030-turn91-radius070-r1.jsonl`.
It completed all 16 corners without a fault in `42.31 s`; lap completion times
were approximately `10.79`, `10.22`, `10.06`, and `10.39 s`. Mean completion
angle was `88.54 degrees`, with no progressive angular degradation.

However, the smaller radius did not improve line placement. Most handoffs
were already `0x02/0x03` in lap 1 and remained biased throughout the run,
although occasional `0x08/0x18` handoffs occurred. This disproves the simple
assumption that matching the `70 mm` sensor offset alone would center the
rolling turn. A more direct remaining cause is the permissive
`reacquire_position_tolerance=0.85`: it accepts OUT2 and OUT1+OUT2 before the
reacquisition controller can move the line toward OUT3..OUT5. The next
candidate should be chosen from visual feedback, with a tighter handoff
position tolerance preferred over another radius change.

The next candidate kept the successful `70 mm / 0.233 m/s` geometry and
tightened `reacquire_position_tolerance` from `0.85` to `0.45`. With the
seven-point normalized geometry this accepts OUT3, OUT4, OUT5 and central
adjacent pairs such as `0x0C/0x18`, while rejecting OUT2 and OUT1+OUT2
(`0x02/0x03`). Regressions verify that the rejected patterns remain in
REACQUIRE beyond the confirmation time. Host tests pass 4/4; the image remains
104,432 bytes Flash and 22,056 bytes SRAM.

The four-lap validation is recorded in
`e25-control-center/logs/e25-four-laps-five-sensor-turn91-radius070-reacquire045-r1.jsonl`.
It completed all 16 corners without a fault in `43.41 s`. Lap completion times
were approximately `10.90`, `10.42`, `10.61`, and `10.72 s`. Thirteen corners
handed off exactly on OUT4 (`0x08`), two used `0x18`, and one used `0x10`.
No `0x02/0x03` handoff remained, compared with the majority of corners in the
wide-tolerance run. Mean turn completion was `88.55 degrees`; stop response
was `0.404 s` with `30.5 mm` coast. The tighter tolerance added approximately
`1.10 s` across four laps but eliminated the biased handoff without adding a
reacquisition timeout. This is the current preferred multi-lap stability
baseline for later gimbal testing.

On branch `tune/e25-exit-acceleration`, the first post-baseline candidate
changed only `CAR_E25_TRACK_ACCEL_MPS2` from `1.20` to `1.60 m/s^2`. The
four-lap run is recorded in
`e25-control-center/logs/e25-four-laps-baseline-exit-accel160-r1.jsonl`.
It completed all 16 corners without a fault, but CLI completion increased from
the baseline's `43.41 s` to `44.64 s`. Mean time from TRACK handoff to
`0.74 m/s` improved from `0.473 s` to `0.371 s` (about `0.102 s` per segment),
but total corner time increased from `21.70 s` to `24.19 s`; corner 10 alone
took `2.53 s`. Thus the intended local acceleration improvement is measured,
but this run does not improve total lap performance. Visual feedback likewise
found no useful improvement, so track acceleration was restored to the tagged
baseline value of `1.20 m/s^2`.

The next isolated trial shortened the original reacquisition confirmation from
`40 ms` to `20 ms` without changing the rolling geometry. The run is recorded
in `e25-control-center/logs/e25-four-laps-baseline-reacquire-confirm020-r1.jsonl`.
It completed 16/16 corners without a fault, but total time increased to
`46.25 s` and mean corner time increased to `1.635 s`. Only 8 handoffs were
centered on OUT4 and four completed on OUT3; mean absolute normalized handoff
position worsened from `1.25` to `3.75` in the raw seven-point scale. Visual
feedback also found the handoff clearly worse. Global `20 ms` confirmation is
therefore rejected and the stable `40 ms` spatial confirmation is restored.

The follow-up candidate separates line prequalification from final yaw-rate
settling. A centered outgoing line inside the broad `88..94 degree` angle
window must remain valid for `40 ms`. Final handoff then requires the tighter
`89..93 degree` window and absolute gyro Z at or below `12 degrees/s` for a
continuous `20 ms`. Line evidence is retained while gyro settles, so this does
not reintroduce the rejected global `20 ms` shortcut and does not move the
physical braking point. Diagnostic telemetry now reports gate flags plus line
and gyro evidence times for log-based verification. Host firmware tests pass
4/4, control-center tests pass 51/51, and the image uses 104,896 bytes Flash
and 22,056 bytes SRAM.

The one-lap dynamic validation is recorded in
`e25-control-center/logs/e25-full-lap-two-stage-gate89-93-line40-gyro20-r1.jsonl`.
It completed 4/4 corners without a fault and every handoff used centered OUT4.
Completion angles were `89.33`, `89.43`, `89.17`, and `89.16 degrees`, showing
that the final angle gate improved angular consistency. However, mean corner
duration was `1.814 s`, compared with about `1.356 s` in the stable four-lap
baseline, and the bounded CLI run completed in `12.96 s`. The diagnostic gate
shows `301..540 ms` of accumulated line evidence but only `20..39 ms` of final
gyro evidence at handoff. Thus the new gyro hold is not the dominant delay;
the controller spends excessive time advancing from the broad 88-degree
prequalification edge to the 89-degree final edge at a very small angular
command. Keep this result as a diagnostic candidate rather than replacing the
stable baseline.

The follow-up keeps the same two-stage gate but applies a bounded
`0.25 rad/s` minimum positive angular command only while the centered line is
valid between the 88-degree prequalification edge and the 89-degree final
edge. At the final edge the target still drops immediately to zero and the
existing 20 ms gyro-stability gate remains mandatory. This is intended to
remove the measured final-degree crawl without weakening line, angle, or gyro
confirmation. A dedicated gate flag makes the short boost observable in the
raw log. Host tests pass 4/4; the image uses 105,000 bytes Flash and 22,056
bytes SRAM. Dynamic validation remains pending.

The one-lap validation is recorded in
`e25-control-center/logs/e25-full-lap-final-approach-floor025-r1.jsonl`.
It completed 4/4 corners without a fault in `12.66 s`; corner completion times
were `1.506`, `1.212`, `2.452`, and `1.514 s`. The first, second, and fourth
corners therefore improved over the preceding two-stage trial, while retaining
completion angles near 90 degrees. The third corner was a separate placement
outlier: the outgoing line remained on OUT2 and could not satisfy the existing
position tolerance until it reached OUT3 at `91.64 degrees`. Because the final
approach floor only activates after a centered pattern is already present, it
did not cause or mask this delay. Handoffs were `0x18`, `0x18`, `0x04`, and
`0x0C`; mean turn was `89.91 degrees`. The result supports the bounded final
approach floor but needs a repeat to distinguish the isolated OUT2 placement
from a systematic trajectory regression.

The unchanged repeat is recorded in
`e25-control-center/logs/e25-full-lap-final-approach-floor025-r2.jsonl`.
It again completed 4/4 corners without a fault, but the third corner again
remained on OUT2 before eventually handing off on OUT3. Corner durations were
`1.400`, `1.512`, `2.625`, and `1.507 s`; the third completed at `92.41
degrees`, while the other corners completed between `89.24` and `90.20
degrees`. This repeat rejects the assumption that the first OUT2 event was a
single-run anomaly. It also confirms the final-approach floor is not the cause:
that floor requires an already accepted central pattern, so it never activates
while the line remains on OUT2. The next isolated change should retain the
central handoff tolerance and add a bounded positive angular recovery floor
for the observed OUT2 condition, rather than accepting the biased handoff.

The recovery is implemented as a symmetric position-based rule rather than a
third-corner or fixed-sensor exception. While a valid contiguous line is
outside the central handoff tolerance in the protected `88..94 degree` window,
positive line position receives at least `+0.25 rad/s` and negative line
position receives at most `-0.25 rad/s`. Returning to the central band removes
the recovery floor immediately and preserves the existing two-stage handoff.
OUT2/OUT6 therefore remain invalid completion patterns. Regressions cover both
directions, verify both wheels remain forward, verify the angle-window guard,
and reject unsafe configuration above the reverse-rate limit. Host tests pass
4/4; the image uses 105,232 bytes Flash and 22,056 bytes SRAM. Dynamic
validation remains pending.

The first symmetric-recovery run is recorded in
`e25-control-center/logs/e25-full-lap-symmetric-outer-recovery025-r1.jsonl`.
It completed 4/4 corners without a fault, but total CLI time was `13.30 s`.
The recovery condition moved to the fourth corner, proving the rule was not
corner-specific. It asserted continuously while the line moved from OUT2 to
OUT2+OUT3, but `0.25 rad/s` required about `0.54 s` and advanced yaw from
roughly `88.3` to `93.3 degrees`; completion followed on OUT3 at `92.93
degrees` with a `2.423 s` corner duration. At the `0.18 m/s` exit speed this
floor corresponds to an approximately `0.72 m` radius and is too weak for a
timely lateral correction. The isolated R2 candidate raises the symmetric
floor and reverse clamp to `0.45 rad/s`, retaining forward wheel motion and all
handoff gates. Dynamic R2 validation remains pending.

The `0.45 rad/s` validation is recorded in
`e25-control-center/logs/e25-full-lap-symmetric-outer-recovery045-r2.jsonl`.
The first corner began with the outgoing line on OUT1. Strong recovery moved
it through OUT2 and OUT2+OUT3 to OUT3, but the floor retriggered on the
near-boundary OUT2+OUT3 pattern (`|position| = 0.50` versus the `0.45`
completion tolerance). The resulting overshoot and reversal reached centered
OUT3 with 60 ms of line evidence only as the unchanged `2.5 s` safety timeout
expired. The mission stopped safely with `CORNER_NAVIGATION / REACQUIRE_TIMEOUT`.
To remove this bang-bang boundary behavior without weakening handoff criteria,
strong recovery now activates only beyond normalized position `0.60`.
Positions from `0.45` through `0.60` retain the original proportional control.
Regressions cover the hysteresis boundary and pass 4/4; the image uses 105,280
bytes Flash and 22,056 bytes SRAM. Dynamic validation remains pending.

The hysteresis validation is recorded in
`e25-control-center/logs/e25-full-lap-symmetric-outer-recovery045-hyst060-r1.jsonl`.
It completed 4/4 corners without a fault in `12.74 s`. Corner durations were
`1.616`, `1.514`, `2.221`, and `1.719 s`; completion angles were `90.12`,
`89.51`, `92.71`, and `89.61 degrees`. Strong recovery activated only on the
third corner for about `0.30 s`, moving the pattern from OUT1+OUT2 toward
OUT2, and did not retrigger on the near-boundary adjacent pattern. Thus the
hysteresis removed the previous bang-bang timeout and reduced the repeated
biased-corner delay from `2.45..2.63 s` to `2.22 s`, but did not eliminate it.
The remaining delay is structural: yaw-only rolling recovery must over-rotate
to translate a large lateral offset into the central handoff band. Further
increasing the floor would trade more overshoot for limited time gain. A
future candidate should separate final yaw settling from low-speed lateral
alignment rather than increasing this floor again.

The next candidate implements that separation as a three-tier handoff instead
of applying more yaw-only recovery.  The rolling turn still settles against
the `91 degree` target and the independent `20 ms` gyro gate.  A valid outgoing
line is then classified by its seven-point normalized position:

- OUT3..OUT5 (`|position| <= 0.45`) retains the direct, centered handoff.
- OUT2/OUT6 (`|position| <= 0.80`) enters `ALIGN_LINE` at `0.18 m/s`.
- OUT1/OUT7 and patterns containing the extreme sensor enter
  `EDGE_RECOVER` at `0.12 m/s`, then promote to `ALIGN_LINE` after moving
  inside the near-line band.

Both recovery states run the normal lateral controller against the theoretical
heading of the next edge.  The mission vertex is deliberately not counted,
full cruise acceleration is not enabled, and the next corner detector is not
rearmed until the line is back inside the central band for `40 ms` with angle
and gyro guards satisfied.  `ALIGN_LINE` and `EDGE_RECOVER` have independent
`1800 ms` and `1000 ms` fail-safe timeouts and retain the existing
`35..115 degree` yaw envelope.  Navigation state codes `6` and `7` plus the
existing gate telemetry make the new path visible in CLI and web logs without
changing the established state codes used by the analyzer.  Host firmware
tests pass 4/4, control-center tests pass 51/51, the production web build
passes, and the firmware image uses 106,152 bytes Flash and 22,056 bytes SRAM.
Dynamic validation is pending.

The first one-lap dynamic validation is recorded in
`e25-control-center/logs/e25-full-lap-tiered-handoff-v1-r1.jsonl`.  It
completed 4/4 corners without a mission or navigation fault and the bounded
CLI run finished in `15.75 s`, after which the runtime tuning was restored to
the safe defaults.  All four corners entered a recovery tier: corners 1 and 4
entered `EDGE_RECOVER` on `0x03`, while corners 2 and 3 entered `ALIGN_LINE`
on `0x02`.  They completed on `0x08`, `0x04`, `0x0C`, and `0x0C`, confirming
that the hierarchy recovered every biased placement before counting the
vertex.  Corner durations were `2.924`, `2.172`, `2.507`, and `2.728 s`; final
turns were `93.57`, `93.93`, `92.74`, and `93.42 degrees`.  The line-alignment
portion alone took approximately `1.21`, `0.71`, `0.99`, and `1.11 s`, with an
additional `0.20 s` edge tier on corners 1 and 4.  Functionally the candidate
is safe and deterministic, but it is not a performance baseline: waiting for
the strict yaw gate leaves every outgoing line on OUT1/OUT2, and the low-speed
lateral alignment then adds substantially more time than the prior stable
handoff.  Visual smoothness and placement feedback are required before the
next isolated change.

The unchanged repeat is recorded in
`e25-control-center/logs/e25-full-lap-tiered-handoff-v1-r2.jsonl`.  It again
completed 4/4 corners without a fault, but finished in `12.95 s`.  Only the
first corner needed recovery (`0x03 -> EDGE_RECOVER -> 0x02 -> ALIGN_LINE`);
the remaining three completed directly in REACQUIRE on `0x04`, `0x08`, and
`0x04`.  Corner durations were `2.519`, `1.616`, `1.414`, and `1.415 s`, and
turns were `93.75`, `89.27`, `89.49`, and `89.63 degrees`.  Compared with R1,
the same firmware can therefore range from every corner needing lateral
alignment to only the first corner needing it.  The tier logic behaves as
designed when invoked, but the incoming/turn placement that decides whether
it is invoked is not yet repeatable enough to make this candidate a baseline.
