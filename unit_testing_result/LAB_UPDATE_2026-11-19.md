# November 19 lab update

The team reported successful operation of [Autonomous_IMU_Lab_Test](../robot_validation/Autonomous_IMU_Lab_Test/Autonomous_IMU_Lab_Test.ino) after the latest changes.

- Cruise starting PWM150, target25cm/s, maximum170.
- Approach starts at35cm plow clearance with PWM110 and target15cm/s. Cruise resumes beyond40cm.
- Either IR input or20cm plow clearance triggers stop, reverse and turn recovery.
- New obstacle events alternate left/right. Line recovery directions are unchanged.
- Ultrasonic sensor offset is4cm behind the plow.
- IMU errors select timed fallback. Encoder calibration remains provisional.

The plow was installed and copper shielding applied to the IMU and wiring. The report does not establish whether the successful run used gyro or timed fallback. No new physical speed, angle, stopping-distance or clearing-rate measurements were supplied.

Software checks and Due compilation passed. The team statement supports functional operation, not completion of all acceptance trials.
