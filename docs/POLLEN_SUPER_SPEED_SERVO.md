# POLLEN 25-4 Super Speed swap

The configured replacement is goBILDA **2000-0025-0004**, the standard 300° Super Speed in positional mode. It has the same nominal 0.15 shaft degrees per microsecond, clockwise response to increasing PWM, 4 µs deadband, and 50 Hz frame as the 25-3. With the existing external gearing, POLLEN still uses a 1500 µs nominal home and 636–2364 µs PWM bounds. Verify the SKU before running the turret. The 5-turn Super Speed (2000-0025-0504) has a different 0.90°/µs scale and requires its own travel setup. [25-4 standard specifications](https://www.gobilda.com/2000-series-dual-mode-servo-25-4-super-speed/) · [25-4 5-turn specifications](https://www.gobilda.com/2000-series-5-turn-dual-mode-servo-25-4-super-speed/)

At 4.8 V the standard 25-4 is rated for 0.055 s per 60° unloaded and 55 oz-in stall torque. The 25-3 was rated for 0.11 s per 60° and 110 oz-in at the same voltage. The turret keeps its existing 360 shaft degrees/s ramp cap, 1,800 shaft degrees/s² acceleration and 30 ms camera exposure response estimate until the installed mechanism is measured. The servo's advertised travel time describes unloaded motion. [25-4 specifications](https://www.gobilda.com/2000-series-dual-mode-servo-25-4-super-speed/) · [25-3 specifications](https://www.gobilda.com/2000-series-dual-mode-servo-25-3-speed/)

After mounting the standard servo, use **POLLEN Servo ONLY** with the flywheel off. At home (1500 µs), check that the launcher points straight ahead. Check travel in small steps and measure the actual angle at roughly 1070 and 1930 µs from both directions. Those pulses nominally model about +99.5° and −99.5° of turret rotation. If measured center or scale changes, update `POLLEN_FORWARD_PULSE_US` and `POLLEN_TURRET_DEGREES_PER_US` in `TurretServo.java` from those readings. Check the full intended travel before running automatic tracking.

## December 11 late aim switches

On the current checkout, a single 0.15° overrun moved the servo goal from −199.75° to +159.90° in the desktop replay. An established travel branch now waits for 60 ms of continuous overrun when the demand is less than 0.50° beyond the limit. A return inside travel clears the timer, and an overrun of 0.50° or more still wraps on that update. The replay also covers a small late Limelight correction while aiming at the same CELL. If usable tags from the same exposure disagree on which CELL is raised, the tracker keeps the previous target and waits for a consistent frame. The tracker logs CELL and wrap changes as they happen. The Control Hub was disconnected during this check. [Desktop replay](../tests/turret/PollenLateSwitchChecks.java)

## December 4 aim and RPM regression

The standard 25-4 SKU was confirmed. The team reported aiming errors during motion and after stopping, with good shots on the right from the Red-side viewpoint and poor RPM on the left. The prior servo-swap commit changed the expected-model label and comments. Its PWM direction, pulse limits, angle calibration, ramp, and camera timing stayed the same.

### Aim and RPM handoff

Leaving a Limelight zone discarded the observed aiming point but retained the selected CELL. The CELL selection could then survive indefinitely even after crossing the field. The opposite-side A6 reproduction previously kept `AUDIENCE` at the Blue Back corner. That selected the old opening and sent the flywheel to its distance fallback because the pose was outside the selected CELL's heat-map strips. The fix checks for a confirmed field-half change during Pinpoint-only tracking. The first sample on the destination half beyond the existing 2-inch center deadband can reselect the mapped CELL once any active sweep finishes. Same-half exits keep the selected CELL. In-zone dropout, fresh Limelight observations, and manual selection retain their existing behavior. The mirrored four-ball A6 cases now request 2800 RPM from the heat map. This is a reproduced software failure mode. A fresh left/right field log is needed to establish whether it occurred in the reported shots. [Cross-field replay](../tests/turret/PollenCrossFieldChecks.java)

### Torque and installed response

The paired replay drives both servo models through identical whole-pulse commands from the production tracker, with a 50 Hz PWM phase, variable control-loop timing, inertia, static and moving friction, angle-dependent cable load, backlash, and deadband. It uses a linear torque–speed approximation from goBILDA's unloaded and stall ratings at 4.8 and 6.0 V. The shaft-side friction values and inertia are assumptions. At 4.8 V the 25-4 stall rating is about 0.39 N·m at the servo shaft, compared with 0.78 N·m for the 25-3. At the existing 360°/s shaft command cap, the two linear approximations both provide about 0.26 N·m. The reduced near-zero-speed torque matters most when breaking free, reversing, or holding against a load. Both servos list 2 A stall current at 4.8 V. A direct Control Hub port shares a 2 A supply with its paired port. Actual servo wiring and loaded rail voltage are unconfirmed. [Load replay](../tests/turret/PollenServoLoadReplay.java) · [Control Hub specifications](https://docs.revrobotics.com/duo-control/control-system-overview/control-hub-basics)

Two seeds each tested 192 routes per voltage and load pair, for 3,072 paired routes. At 4.8 V and 0.04 N·m of assumed moving friction at the shaft, the 25-4 settled at 0.29° RMS in both seeds. At 0.28 N·m, its exposure-angle error was 27.92–32.45° RMS, compared with the 25-3's 4.45–4.67°. The 25-4's stopped error in that cohort was 1.59–4.26° RMS. Near stall, some runs barely moved. Restricting the 0.28 N·m cohort to exposures with at most 8° of command travel over the preceding 120 ms still left 10.74–12.80° RMS on the 25-4. A quiet command history cannot verify physical shaft position in this condition. The software uses the existing motion profile and camera response estimate pending installed angle measurements.

For the robot comparison, record one right-side shot and one left-side shot from the Red-side viewpoint using the same known ball count. Save the Pinpoint pose, selected CELL, RPM source and zone, requested RPM, and measured RPM before and during feeding. A different lookup isolates the selection path. An RPM drop during feeding isolates speed recovery. If the correct CELL is selected but the launcher points off while stopped, record the physical angle at the three Servo ONLY pulses above from both directions. Compare those readings and a timed reversal with the existing 25-3 if available.

### Verification

The corrected build passed eight cross-field paths, 7,417 tracking assertions, 44,488 stress assertions, the 10,585-point map grid, fixed-location turns and the independent rotation holdout, two exposure seeds, 35 flywheel fault checks, 48 mirrored tile cases, and 192 RPM and boost lookups. The offline debug APK passed signature verification. ADB listed no connected Control Hub.

The CAD corner and regional aim sweeps and the midfield shot replay also ran. In the general shot replay, 196 of 2,016 automatic shots settled in the CELL with the nominal exit-speed assumption. A 6% lower exit-speed assumption gave 643 and a 6% higher assumption gave 2 in the same cohort. The large spread calls for an actual loaded exit-speed or paired shot measurement before changing the left-side RPM table.

### Low-speed tracking

During a slow strafe or turn, the 0.30° stationary deadband could hold the command until the bearing drifted far enough for a correction. The Pinpoint map controller now averages two consecutive bearing changes and looks for three consecutive updates in the same direction before using its existing 0.05° fine deadband. The stationary settling rule, wrap logic, and shaft speed and acceleration limits still apply. Twenty-four cases paired 10, 20 and 40 ms loops with slow turns and strafes in both directions, with and without ±0.02° alternating heading jitter. Clean baseline tests reached 0.30° of peak command error and sent up to 2 µs in a single update. The new cases stayed at or under 0.05° and sent at most 1 µs per update. The longest unchanged pulse interval in these slow routes went from about 520 to 440 ms. These are control and PWM results. The 25-4 specifies a 4 µs internal deadband width, and the installed gearing, friction and backlash can still affect physical smoothness. [Low-speed replay](../tests/turret/PollenCreepTrackingChecks.java)

## December 5 tracker audit

| Failure path | Finding and correction |
| --- | --- |
| Pinpoint close holds | At 19 in from the hinge and on the centerline, rotating in place could trigger a hold at 264 of 360 headings. Hinge and opening proximity now compare the farthest possible pivot position from the Pinpoint reference. The actual bearing still uses the heading-rotated pivot. |
| Reversal during a wrap | The committed branch could cross the other end of travel. The controller chased a clipped goal that was 20.39° off in the reversal replay. It now switches to the reachable equivalent angle as soon as the committed branch is out of travel. A small recross still preserves the committed sweep. |
| Vision dropout and zone crossing | A missed exit could carry the old CELL into the opposite Limelight zone indefinitely. The two rectangles now have separate identities. Exit clears the correction, and a resolved field-half crossing can select its CELL when vision expires. A usable live exposure still has immediate priority. |
| Dynamic map lag | Filtering the entire field target lagged the current pivot by up to 0.172° in the strafe replay. The tracker now evaluates dynamic aim at the current pivot every loop and fades only the residual from a same-CELL vision handoff. Fixed mode still uses the CAD coordinates. |
| Pose and exposure timing | The tracker now rejects Pinpoint samples older than 150 ms and replans an interrupted wrap after a long pose gap. A camera frame can wait for bracketing pose history at its original exposure time. A post-wrap frame needs its entire modeled servo-angle window clear of the sweep. |

The new replay covered 1,728 pose-and-heading combinations across both modes and alliances. It tracked in 1,632 cases and held in 96 cases directly under a mapped opening. Peak settled error after whole-pulse conversion was 0.116° with fixed CAD aim and 0.115° with dynamic aim. The replay also checked both sweep directions, hinge recovery, stale pose samples, and same-CELL vision fades. [Audit replay](../tests/turret/PollenAimAuditChecks.java)

In **Pollen Tracking Test**, `Pinpoint aim` displays the compiled mode. Set `USE_DYNAMIC_PINPOINT_AIM` to switch modes. The APK defaults to fixed CAD aim. The startup fallback assumes (72, 72) in facing the Blue wall unless a saved autonomous pose supplies the field start. The start position and heading need to match where the robot is placed. Pinpoint can select a mapped CELL by field half, while live Limelight can identify which CELL is actually raised.

Expected holds include homing, missing or stale localization, and close positions under the HIVE. Record one episode with the flywheel off and the Driver Station showing `POLLEN target`, `Aim hold`, `Aim command`, `Servo command`, and Pinpoint pose. A changing pulse with a stationary launcher calls for a robot check of binding, calibration, load, or servo power. The tracker estimates shaft angle from the command history, so a correct modeled pulse cannot establish physical launcher alignment.

## December 5 motion prediction and dynamic aim speed

While the chassis strafes, the turret's finite response makes a command aimed from the current pose arrive late. The tracker now predicts 50 ms of translation from the most recent 60 ms of Pinpoint history. It requires an actual intermediate pose, matching travel directions, and a window without missing pose samples. A single position jump on a stationary robot initially fooled the interpolated midpoint at 25 Hz. The replay now rejects that jump at 25 and 50 Hz. Combined translation and heading prediction stays within the existing 8° bound. The present bearing still chooses the wrap branch.

| Independent holdout, 192 routes per row | Modeled moving error before | With translation lead |
| --- | ---: | ---: |
| Fixed, strafe | 1.667° RMS | 0.671° RMS |
| Fixed, turn and strafe | 2.296° RMS | 1.596° RMS |
| Dynamic, strafe | 1.971° RMS | 0.912° RMS |
| Dynamic, turn and strafe | 2.360° RMS | 1.599° RMS |

A separate rate test injected one bad gyro reading during a 50°/s turn. It shifted the requested bearing by 5.293° in the previous controller. The new check uses the preceding rate only when the measured heading change agrees with it and both disagree strongly with the new rate. The same spike then caused 0.000° of extra command. On the 1,024-route rotation holdout without translation history, moving RMS went from 8.253° to 8.202° and fault-window RMS went from 12.897° to 12.565°. Wrap counts and the 95th-percentile stopped error matched.

With recorded translation history in the same rotation holdout, fixed-mode moving RMS went from 8.253° to 8.201°. The 95th-percentile peak improved overall from 38.995° to 38.785°, while the subset without injected rate faults rose from 39.358° to 39.763°. The degree-scale peaks include routes with fast chassis motion and assumed actuator speed and delay.

The dynamic launcher-clearance search now reuses the fixed yaw samples and hoists speed calculations out of its inner loop. Across 8,192 paired positions, the largest coordinate difference was 1.81 × 10⁻¹⁴ m. The median of seven warmed desktop passes was 53.248 to 43.049 µs per calculation. This measures the dynamic calculation alone. Control Hub loop timing, servo response, and shot placement still need robot measurements. [Motion replay](../tests/turret/PollenMotionLeadChecks.java)
