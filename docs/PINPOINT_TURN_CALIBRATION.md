# Pinpoint turn calibration

Pinpoint reports the location of a chosen point on the chassis. Its X pod offset is the forward pod's sideways distance from that point, positive to the left. Its Y pod offset is the strafe pod's longitudinal distance, positive forward. A wrong pod offset can make the reported chassis point move during a stationary turn. The turret pivot is a separate point, located by an offset from that same chassis datum. [goBILDA User Guide](https://www.gobilda.com/content/user_manuals/3110-0002-0001%20User%20Guide.pdf#page=2)

The December 4 photos and Hub log show 0.47 in and 0.81 in of Pinpoint displacement. If each turn were perfectly stationary about the chosen datum, one would imply pod offsets of approximately (−134.94, −74.76) mm and the other (−144.82, −79.57) mm. The sets disagree by about 10 mm on X and 5 mm on Y. There is no independent floor measurement for either turn, so the shared configuration stays at (−134.77, −82.95) mm.

## Driver Station test

1. Mark the floor under the physical chassis reference used for the existing pod and turret measurements. Use a clear area with the pods seated normally. Start **Test → Pinpoint Turn Calibration**. The test reads the existing Pinpoint calibration, drives no motors, and makes no pose-reset or Auto-pose handoff calls.
2. With the robot stopped on the mark, press **A**. Turn the robot by hand about that mark by 45–170°. Stop and press **B**. Repeat at other headings with at least two turns in each direction. Repeat a trial if the mark and chassis reference move apart.
3. Read the candidate X/Y pod offsets and held-out drift. The test fits each trial from the others to check repeatability. Repeat the full measurement before using a candidate. A large cross-check residual can indicate real chassis translation, pod slip or heading error. The tester does not write the candidate to the device or source.
4. Once the same correction repeats with small residuals, change `xPodOffset` and `yPodOffset` in `Constants.localizerConfig` and repeat the marked-floor turns with the updated values. Establish your normal field pose before the next drive test. If the chassis datum itself has changed, remeasure the turret offset from that same datum.

For a fixed chassis point, the reported displacement from a constant reference error is `(R_end − R_start) × (forward, left)`. The test fits that vector from the turn chords and adds its left and forward components to the configured X and Y pod offsets respectively. Using partial turns is important. At exactly one full turn, the chord from a fixed reference error is zero.
