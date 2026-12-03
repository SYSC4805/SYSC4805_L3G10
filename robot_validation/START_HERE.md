# Run the snowplow

Open [Autonomous_Arena_Final.ino](Autonomous_Arena_Final/Autonomous_Arena_Final.ino) in Arduino IDE. Select **Arduino Due (Programming Port)** and upload with motor power off. Power the same USB port from the power bank for the arena run. It starts after the 3-second delay and sensor checks without A7, an IMU or a serial start command.

The 290-second clock starts at the first cyan READY after blue startup. It continues through recovery and watchdog reboots. White means complete, blinking cyan means sensor wait, and blinking red means fault or recovery. The motor power switch stops motion. Power cycling starts a new run. Optional serial at 115200 baud: `s` stop, `f` new run, `w` inject a watchdog fault while stopped.

- **Motion:** initial cruise PWM 150, approach 110, reverse 125, turn 200. A modelled quarter turn takes 950 ms. Encoder feedback remains active with provisional calibration.
- **Obstacle sensing:** forward sonar and two outward-facing IR sensors. Sonar sits 5 cm behind the plow. Approach at 35 cm clearance, cruise again above 40 cm, and recover at 7.5 cm or on confirmed IR detection. Recovery stops, reverses and turns. New obstacle events alternate turn direction. Tape keeps its side-based priority.
- **Watchdog trial:** upload [Watchdog_Arena_Test.ino](Watchdog_Arena_Test/Watchdog_Arena_Test.ino). It stops the motors and hangs once at 30 seconds. Check for reset, five seconds of blinking red, three seconds of startup and automatic resumption when clear. Record the reset, resumed motion and stop times from the same clock. Expect stop at the original deadline. Restore the final sketch afterward.

## Earlier bench sketches

[Distance and speed](Distance_Speed_Validation/Distance_Speed_Validation.ino) and [turning](Turn_Validation/Turn_Validation.ino) are separate tests. Keep `HeadingProvider.h` beside its sketch. Distance/speed: `m` manual roll, `c`/`f` slow/cruise, `d` encoder distance, `1`/`2`/`3` PWM test, `s` stop, `z` idle reset. Turns: `l`/`r`, `s` stop. Bench motion ignores tape and obstacles. The [earlier autonomous build](Autonomous_SimHeading_Watchdog/Autonomous_SimHeading_Watchdog.ino) is archived development code.
