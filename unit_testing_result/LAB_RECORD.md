# Robot development and lab results

| Work | Recorded result | Record |
| --- | --- | --- |
| Motor drive | Forward, reverse and both turns worked. Higher turn PWM was needed under floor load. | [Motor tests](../motor_tests), [motion files](../motor_code) |
| Boundary sensing | Both line modules distinguished tape and floor. Filtering and hysteresis stabilized detection. | [Sensor tests](../AJ_Tests), [readings](PROGRESS_LOG.md) |
| IR and range | Stop and recovery worked. ToF became unreliable with motors active. Switched to ultrasonic, resolved echo wiring, then moved IR modules outward. | [Sensor tests](../AJ_Tests), [November integration](LAB_UPDATE_2026-11-19.md) |
| Encoders | Both wheels registered pulses. Ten-revolution trials: left 100/100/100, right 100/101/103. Motor-on readings lack a matching physical distance/time reference. | [Calibration observations](PROGRESS_LOG.md), [bench sketch](../robot_validation/Distance_Speed_Validation) |
| Heading | IMU I2C remained unreliable after shielding. Timed turns at PWM 200 gave approximate quarter turns during tuning. Serial degrees are modelled. | [Turn bench sketch](../robot_validation/Turn_Validation), [motion files](../motor_code) |
| State indication | Common-cathode LED driven by the Due. Team verified colours and states. | [Earlier observations](PROGRESS_LOG.md), [final run guide](../robot_validation/START_HERE.md) |
| Watchdog | Earlier stopped-motor injection produced `reset_type=2` and zero motor commands. Final retained deadline passed simulated reset tests. The team confirmed automatic recovery and completion on portable power. | [Earlier serial log](watchdog_serial_output), [final hardware checks](FINAL_HARDWARE_CHECKS.md), [software checks](FINAL_SOFTWARE_CHECKS.txt) |
| Arena | Small plow installed. Five autonomous runs cleared 78 to 90 cubes, with zero resets, interventions or exits over 5 cm. The reported recovery counts were 1, 0, 1, 0 and 1. Every run included obstacle contact. | [Run results](arena_runs_2026-12-03.csv), [scoring and limitations](ARENA_RESULTS.md) |

The team selected the final PWM settings during plowing. Independent physical speed, angle and stopping-latency measurements were not recorded with the final runs.
