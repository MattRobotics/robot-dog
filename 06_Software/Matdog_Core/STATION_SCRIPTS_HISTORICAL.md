# Station scripts — HISTORICAL / SUPERSEDED

**Status:** historical, not for operational use. Annotated on 2026-12-14 during the repository
consolidation; updated on 2026-12-15.

The ten scripts below belong to the **Station-mediated** phase, when NormaCore Station owned the
ST3215 serial bus. The ESP32-S3 coprocessor now owns the bus (see
[ARCHITECTURE.md](../../01_Docs/02_Architecture/ARCHITECTURE.md)), so none of them is part of a
current procedure. They import NormaCore from a local checkout in `~/norma-core`
(`NORMACORE = Path.home() / "norma-core"`). That checkout is **no longer an operational
prerequisite** of MATDOG: only three historical test files still depend on it (see below). The
`MattRobotics/norma-core` fork was retired on 2026-12-15 (archived, then deleted from GitHub).

| Script | Station use | Callers and tests in this repository |
|---|---|---|
| `calibration/matdog_capture_visual_zero.py` | read-only capture of the visual zero | `matdog_apply_visual_zero.py`; two `test_matdog_capture_visual_zero_*` tests |
| `calibration/matdog_digital_zero_calibration.py` | EEPROM digital-zero offsets (12 servos) | none |
| `calibration/matdog_endstop_station_readonly_watch.py` | read-only end-stop watcher | `test_matdog_calibration_gate.py`, `test_matdog_endstop_station_readonly_watch.py` |
| `calibration/matdog_endstop_station_telemetry.py` | read-only telemetry bridge | `matdog_endstop_station_readonly_watch.py`, `test_matdog_endstop_station_telemetry.py` |
| `calibration/matdog_leg_hold_probe.py` | HOLD probe on one leg (torque on) | none |
| `calibration/matdog_live_joint_monitor.py` | read-only joint monitor | `test_matdog_calibration_gate.py` |
| `calibration/matdog_micro_probe.py` | single-servo direction probe (motion) | `matdog_micro_probe_diagnostic.py` |
| `calibration/matdog_visual_zero_pose_probe.py` | coordinated move to the visual zero | `test_matdog_calibration_gate.py` |
| `hardware/matdog_c5_supervised_first_stand_executor.py` | supervised first stand (motion) | `test_matdog_calibration_gate.py` |
| `kinematics/matdog_leg_fk_live.py` | live FK from Station telemetry | `test_matdog_calibration_gate.py`, `kinematics/tests/test_matdog_leg_fk_live.py` |

## Why the files are not edited, and what their tests need

- Eight of them (all the `calibration/` scripts) are pinned by SHA-256 in
  [`geometry_proof_receipt.json`](../../09_Logs/Validation_Reports/Motion_Night_Run_2026-10-12/geometry_proof_receipt.json),
  and the current files still match those hashes. Editing them, even with a comment, would break that
  link between evidence and source.
- Three test files import a Station script at module level, so they need a NormaCore checkout in
  `~/norma-core` (`software/station/shared/station_py` and
  `target/gen_python/protobuf/drivers/st3215/st3215.py`, both tracked in the NormaCore repository):
  `test_matdog_capture_visual_zero_paths.py`, `test_matdog_endstop_station_readonly_watch.py` and
  `test_matdog_endstop_station_telemetry.py` (24 tests). Without that checkout pytest stops while
  collecting `calibration/`. On 2026-12-14 the three files passed with NormaCore restored from the
  archived history, without GitHub. To run the whole calibration suite, keep a local NormaCore
  checkout or restore one from the archive. Making these tests independent of NormaCore would be a
  separate change.
- The other tests check the scripts statically or with stubs and do not need NormaCore.

Do not delete or move them without a separate decision. Do not run them: they need the retired
Station runtime and, for the probes and executors, they move hardware.
