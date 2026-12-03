# Software tests

Requires Python 3 and clang++ or g++. From this folder:

```sh
python3 -B run_current_source_tests.py
```

Tests use packaged sketches, mocked hardware and synthetic measurements. Older `*_test.cpp` files are snapshots. Passing checks do not prove physical performance.

## Final arena firmware checks

Run from the repository root with Python 3 and `clang++`:

```sh
python3 -B AJ_Tests/test_final_sensors.py
python3 -B motor_tests/test_final_motion.py
python3 -B robot_validation/software_tests/test_arena_watchdog.py
```

These run the final sketch against simulated Arduino inputs and registers. They cover sensor decisions, motion and watchdog recovery logic. Use the arena records for physical observations.
