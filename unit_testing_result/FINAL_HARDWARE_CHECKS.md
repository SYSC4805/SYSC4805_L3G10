# Final hardware checks

| Check | Sketch | Team observation |
| --- | --- | --- |
| Watchdog recovery | `Watchdog_Arena_Test.ino` | The portable-power trial showed the expected stop, automatic resumption, and completion on the original run clock. |
| Demo preparation | `Autonomous_Arena_Final.ino` | The final sketch was reflashed and completed a standalone run on the power bank. It remains flashed for the demo. |

The five earlier arena runs recorded zero resets. The deliberate watchdog trial was a separate run. The team confirmed the sequence by observation. Exact event times and a serial reset code for that trial were not supplied, so this record establishes functional recovery rather than measured reset latency. The demo sketch keeps the hardware watchdog enabled with deliberate fault injection disabled.
