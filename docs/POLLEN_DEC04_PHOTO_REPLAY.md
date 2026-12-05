# POLLEN December 4 photo replay

All four Driver Station images show Blue Audience in `PINPOINT_MAP`. The retained Control Hub log matched each pulse and reported pose. The scene pairings use the attachment order and the visible chassis orientation. Each telemetry image appears beside its likely scene.

| Robot photo | Telemetry photo | Pinpoint X, Y in | Heading | Target X, Y in | Field target | Pulse | Field tile | RPM lookup |
| --- | --- | --- | ---: | --- | ---: | ---: | --- | --- |
| 1 | 2 | 13.45, 12.36 | +90.89° | 85.24, 56.57 | 33.85° | 1746 µs | A1 | A6 |
| 4 | 3 | 13.77, 12.02 | −1.92° | 85.12, 56.70 | 31.61° | 1355 µs | A1 | A6 |
| 5 | 6 | 31.79, 12.77 | +151.38° | 85.03, 56.98 | 41.76° | 1974 µs | B1 | A5 |
| 8 | 7 | 31.84, 11.96 | −1.51° | 85.26, 56.67 | 39.06° | 1325 µs | B1 | A5 |

The two pairs changed field target by 2.24° and 2.70° as the chassis rotated. The tracker computes the bearing from the turret pivot, which is offset from the Pinpoint reference and moves through an arc when the chassis turns. The reported reference positions also differ by 0.47 in and 0.81 in across the pairs. Neither photo pair establishes physical translation or the actual settled turret angle. Logged commands and pulses are consistent with the map calculation. All four positions are outside the configured Limelight zones. The missing configured USB webcam warning is separate from the Limelight zone gate.

The Driver Station now surfaces Pinpoint X/Y/heading and the selected RPM source, zone and RPM before the detailed aim data. The diagnostic flywheel coordinates are labeled as the lookup frame. The field tile and the RPM lookup zone use different frames. The matching pulses reproduce with the same Blue Audience aim settings, so this change keeps the existing offsets, servo calibration and RPM table. A physical angle reading at the photographed pulses would establish whether the installed turret follows its modeled angle.

The previous master commit referenced the width-aware `PollenMapAim` helper but left the file untracked. The branch now includes that helper so a clean checkout builds.
