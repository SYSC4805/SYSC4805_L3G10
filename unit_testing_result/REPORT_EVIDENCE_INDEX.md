# Final robot evidence

- [Development and lab record](LAB_RECORD.md)
- [Timed-turn and A7 watchdog serial excerpts](DEVELOPMENT_SERIAL_EXCERPTS.txt)
- [Five arena runs](arena_runs_2026-12-03.csv) and [results](ARENA_RESULTS.md)
- [Due build and software checks](FINAL_SOFTWARE_CHECKS.txt)
- [Watchdog and final demo build hardware checks](FINAL_HARDWARE_CHECKS.md)
- [Sketches and trial instructions](../robot_validation/START_HERE.md)

## Progress report records

| File | Contents |
| --- | --- |
| PROGRESS_LOG.md | Team observations |
| watchdog_serial_output | Original log excerpts |
| CURRENT_SOURCE_TEST_RESULTS.txt | Host checks and hashes |
| CALCULATION_RESULTS.txt | Planned value and sensor calculations |
| REQUIREMENT_EVIDENCE_MATRIX.md | Requirement status |
| UNIT_EVIDENCE_MAP.md | Handlers and checks |

From the repository root:

```sh
python3 -B unit_testing_result/verify_report_calculations.py
python3 -B robot_validation/software_tests/run_current_source_tests.py
```

No new hardware measurements or actual labour hours. Empty templates are not results.
