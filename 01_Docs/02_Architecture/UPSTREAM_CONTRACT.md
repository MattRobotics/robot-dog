# MATDOG / NormaCore Upstream Contract

> ## ⚠️ HISTORICAL / SUPERSEDED — not for operational use (annotated 2026-12-14, updated 2026-12-15)
>
> This contract was written for the **Station-mediated** architecture. It never reached a validated
> baseline (every row of *Current Baseline* below stayed `Pending`) and it is **not** a current procedure.
>
> - The **ESP32-S3 coprocessor** owns the ST3215 bus; MATDOG has no runtime dependency on NormaCore.
> - `MattRobotics/norma-core` was a reference fork only. It was **retired** on 2026-12-15 (archived,
>   then deleted from GitHub; repository consolidation). Its MATDOG-relevant commits are kept as bundles in the
>   [historical archive](../../09_Logs/Historical/NormaCore_MATDOG_Archive/README.md); unbundling them
>   needs the fork history, recorded in [EXTERNAL_ARCHIVES.md](../../09_Logs/EXTERNAL_ARCHIVES.md).
> - Do not follow the *Controlled Update Procedure* below.
>
> Current: [ARCHITECTURE.md](ARCHITECTURE.md) ·
> [Station scripts notice](../../06_Software/Matdog_Core/STATION_SCRIPTS_HISTORICAL.md)

## Objective

MATDOG must absorb useful NormaCore updates without copying or modifying the official ST3215 driver unnecessarily.

## Repository Roles

| Role | Repository |
|---|---|
| Official upstream | `norma-core/norma-core` |
| Integration fork | `MattRobotics/norma-core` |
| MATDOG project | `MattRobotics/robot-dog` |

## Files and Interfaces to Monitor

```text
protobufs/drivers/st3215/st3215.proto
protobufs/station/drivers.proto
software/drivers/st3215/
software/station/shared/station-iface/
software/station/clients/station-viewer/src/st3215/
software/station/clients/station-viewer/src/yahboom_dogzilla_lite/
software/station/clients/station-viewer/src/usbvideo/
```

## Compatibility Boundary

The only MATDOG component allowed to depend on raw ST3215 command structures is:

```text
MatdogSt3215Adapter
```

The following components must remain independent of Station protobuf and serial details:

- URDF and mesh geometry;
- calibration format;
- semantic joint names;
- leg forward and inverse kinematics;
- gait generator;
- dashboard semantic API.

## Controlled Update Procedure

1. Fetch upstream changes in `MattRobotics/norma-core`.
2. Compare the monitored files against the last validated baseline.
3. Build the Station frontend and Rust backend.
4. Run MATDOG compatibility tests.
5. Update only the adapter when the ST3215 transport contract has changed.
6. Record the validated upstream and fork commits below.

## Current Baseline

| Item | Value |
|---|---|
| Status | Pending first MATDOG integration |
| Validated upstream commit | Pending |
| Validated `MattRobotics/norma-core` commit | Pending |
| MATDOG integration branch | Pending |
