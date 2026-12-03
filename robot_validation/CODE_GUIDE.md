# Code and review guide

| Area | Main sketch handlers | Existing contribution map |
| --- | --- | --- |
| Tape, obstacle and range | `updateInputs`, `echoChanged`, `updateRange`, `beginBoundary`, `beginObstacle` | AJ, U2/U5/U8. `AJ_src/` and `AJ_Tests/`. |
| Motors and encoder feedback | `driveSides`, `motorsOff`, `encoderSnapshot`, `driveWithSpeedFeedback` | Adam, U1/U4/U7. `motor_code/` and `motor_tests/`. |
| Control, timed heading and display | `controlRobot`, `updateTimedHeading`, `updateStateLed`, `saveRunClock`, `watchdogSetup` | Jayven, U3/U6/U9/F1. `jayven_src/`, `jayven_tests/` and shared integration in `robot_validation/`. |

The final sketch contains the active handlers. The earlier component folders preserve development and bench work. Their code is not linked into the final sketch. The two arena builds share the same logic and differ by the automatic fault injection setting. The console can report the reset cause and original run time.

The Arduino SAM core supplies Arduino runtime APIs and the watchdog functions. The project uses the C math library and Due register definitions. ChatGPT assisted with development, documentation and tests. See the team report for the disclosure. The team should check for any copied third-party snippets and document their sources and extent before claiming compliance with the code review limit.
