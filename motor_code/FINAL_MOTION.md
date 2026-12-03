# Final motion

The active implementation is robot_validation/Autonomous_Arena_Final/Autonomous_Arena_Final.ino. Files in motor_code are earlier component versions, not dependencies of this sketch.

- Motor PWM pins: 6, 8, 10, 12. Direction: 7, 9, 11, 13.
- M1/M2 left, M3/M4 right. Forward levels: LOW, LOW, HIGH, HIGH.
- Initial PWM: cruise 150, approach 110, reverse 125, turn 200.
- Timed turn: 950 ms per modelled 90 degrees. No physical heading measurement.
- Encoder feedback remains active on pins 2/3. Targets: estimated 25/15 cm/s. PWM limits: 40–170, approach at most 125.
- Two empty encoder windows cause a stopped fault and a five-second retry. Overspeed cutoff is disabled.

The team accepted the physical PWM settings. Encoder-derived speeds remain uncalibrated under powered travel and must not be presented as measured ground speeds.

Run from the repository root: python3 motor_tests/test_final_motion.py
This verifies software commands and arithmetic with mocked hardware, not physical speed or turn accuracy.
