# Results

Measured numbers that used to sit at the top of the README. Every SITL
number comes from
[`sitl-verification-summary.json`](sitl-verification-summary.json); the full
per-test tables and setup are in [REFERENCE.md](REFERENCE.md#verification).
None of this is flight data. The X500 V2 has not flown, and the Pi 5, OV9281
and Hailo-8 paths have not run on hardware.

## Live ArduCopter SITL, 2026-12-08

One run, ArduCopter V4.8.0-dev, stock quad-X frame at real time speed,
synthetic camera rendered from simulator truth. 10 of 10 tests passed.
Every number was measured on the wire or from simulator truth.

| Test | Headline result |
| --- | --- |
| Hazard on the landing pad | Abort 0.16 s after injection (0.22 s when only the camera sees it), relanded 0.02 m from the new pad |
| GPS kill, flow return | 20.76 m home with no GPS fix, 0.06 m touchdown error, 39.8 s kill to touchdown |
| Tap-to-inspect orbit | 4.00 m commanded, 4.22 m mean, 8 of 8 frames with the target in view |
| RC override mid-orbit | Yielded 0.225 s after the switch flip, 0 setpoints in the next 10 s |
| Mission upload and AUTO | 8 items, readback identical, landed 0.01 m from home |
| GoTo outside the fence | 4 bad targets refused, 0 setpoints sent |
| Guarded parameter write | Safe write confirmed by readback, protected and armed writes refused with 0 `PARAM_SET` |

That run predates the latency harness (2026-12-14) and the control loop and
console hardening of 2026-12-16 and 2026-12-22. Those changes are covered by
the unit suite and have not been re-run in SITL yet.

## Unit, API and smoke suites

Run of 2026-12-22 on Windows, Python 3.12.

- `pytest`: 1,752 passed, 13 skipped. Twelve skips use a shell-script
  stand-in for binlog-rs that only runs on POSIX, and one needs the real
  binlog-rs tool.
- `pytest tests/smoke -m smoke`: 15 of 15 passed against the real console
  server process, which ran at above-normal priority on a busy PC so the 20 Hz
  loop kept its rate.
