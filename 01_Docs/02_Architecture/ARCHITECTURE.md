# MATDOG Architecture

**Canonical architecture decisions as of 2026-09-20.**

This document owns system contracts and target direction. It does not own the changing physical
population or next milestone; those live in the [root project snapshot](../../README.md). The
development sequence and its dependencies are owned by [`ROADMAP.md`](ROADMAP.md), the technical
pass/fail authorization criteria by
[`DEVELOPMENT_GATES.md`](../../05_Firmware/MATDOG_Controller/DEVELOPMENT_GATES.md).
Implementation wiring lives in [electronics](../../04_Electronics/README.md), and exact firmware
evidence lives in [Controller validation](../../05_Firmware/MATDOG_Controller/VALIDATION.md).

## Status notation

| Label | Architectural use |
|---|---|
| **VALIDATED** | Implemented and exercised on real hardware within the linked scope. |
| **IMPLEMENTED** | Present, but not fully exercised in the relevant hardware configuration. |
| **DECIDED** | Approved contract or direction; implementation may be partial or absent. |
| **TO_TEST** | The implementation or connection still needs its defined validation gate. |
| **TO_DESIGN** | The detailed contract is not frozen. |
| **FROZEN** | Immutable release, tool, or evidence source. |

The complete repository vocabulary, including **SUPERSEDED** and **HISTORICAL**, is defined by the
[root README](../../README.md#status-vocabulary).

## System architecture

```text
HIGH-LEVEL HOST
  ASUS Ubuntu workstation                         current development host
  Jetson Orin Nano Super                          DECIDED future onboard host
  ROS 2 / MoveIt 2, AI, vision, voice, planning   TO_DESIGN / not integrated
          |
          | native USB 2.0 Full-Speed / USB CDC
          | GPIO19 = D-, GPIO20 = D+
          v
PERMANENT MATDOG CONTROLLER — ESP32-S3
  Controller V0.1 platform                        official baseline
  core / USB diagnostics / BNO085                 VALIDATED in USB_ONLY scope
  ServoBus / DALY / LED / power-state baseline    VALIDATED no-motion in ROBOT_POWERED (G3/G3.1)
  Wi-Fi/AP/provisioning V3                      IMPLEMENTED offline, hardware TO_TEST
  OTA single writer + TLS/HMAC adapter           IMPLEMENTED offline, ingest 0; TO_TEST
  maintenance / service / calibration modules     TO_DESIGN
  motion / IK / gait / stabilization              TO_DESIGN, later
          |
          | UART: GPIO17 TX -> driver RX
          |       GPIO18 RX <- driver TX
          |       shared GND, 1 Mbps
          v
SEEED BUS SERVO DRIVER
          |
          v
FEETECH ST-3215-C018 BUS
  17 canonical allocation slots
  13 servos physically installed today
```

The Controller is a permanent runtime, not a disposable bring-up sketch. New operational
capabilities are integrated behind reviewed module and safety boundaries.

## Responsibility split

| High-level host | ESP32-S3 MATDOG Controller |
|---|---|
| ROS 2 / MoveIt 2 integration | sole ST3215 bus ownership |
| AI, vision, voice, and planning | joint-to-actuator conversion |
| UI and semantic behavior | deterministic real-time execution |
| high-level motion intent | IMU acquisition and future stabilization |
| logging and fleet/user workflows | battery telemetry, health, watchdog, and safety |
|  | future diagnostics, maintenance, service, QC, provisioning, and calibration |

The high-level host sends semantic intent. In normal operation it does not send raw encoder targets
or own the ST3215 protocol. The application-level host command/telemetry protocol is **TO_DESIGN**.

## Permanent Controller direction

One MATDOG Controller firmware will integrate, in reviewed stages:

1. Diagnostics
2. Maintenance
3. Service
4. Servo QC
5. Provisioning
6. Full Leg Calibration
7. Wi-Fi / OTA
8. host transport
9. Embedded Web UI / Control & Service Dashboard (see the dedicated section below)
10. later Motion / IK / Gait / Stabilization

Controller V0.1 is the platform baseline, not a motion controller. It already implements the
module boundaries and read-only/safety surfaces documented in the
[Controller README](../../05_Firmware/MATDOG_Controller/README.md). A listed target capability is
not validated merely because its precursor or standalone tool exists.

## Servo allocation versus installation

These are separate facts with separate owners:

- The canonical allocation is **17** unit/joint/bus-ID slots, owned by
  [`MATDOG_SERVO_ALLOCATION.yaml`](../../06_Software/Matdog_Core/config/MATDOG_SERVO_ALLOCATION.yaml).
- The current installed population is owned by the [root README](../../README.md#physical-hardware-today):
  12 leg servos plus `NECK_ROTATION` ID 51, for **13 installed**.
- IDs 52 `NECK_PITCH`, 53 `HEAD_ROTATION`, 54 `HEAD_PITCH`, and 55 `JAW` remain allocated
  but are intentionally absent today.

Physical absence never authorizes deletion or reassignment of a canonical allocation entry.

## Servo-bus and calibration contracts

1. The ESP32-S3 is the sole operational owner of the ST3215 serial bus.
2. Exactly one bus owner may exist at a time.
3. `GoalPosition` uses the unsigned `0..4095` domain; signed wrap is forbidden.
4. `PositionOffset = 0` is the persistent baseline for all 17 allocated units.
5. Mechanical mounting error is corrected mechanically, never hidden by rewriting
   `PositionOffset`.
6. `CalibrationOfs`, one-key-middle, factory reset, and broadcast writes are forbidden.
7. The C018 model word is read at register `0x03` (expected `777`), never `0x00`.
8. Allocation, physical installation, servo persistent state, and joint calibration remain
   separate layers.
9. Only current-installation calibration can authorize motion.

The machine-readable calibration state remains
`CALIBRATION_RESET_PENDING_FULL_RECALIBRATION` with hardware motion unauthorized in
[`MATDOG_JOINT_CALIBRATION.yaml`](../../06_Software/Matdog_Core/calibration/MATDOG_JOINT_CALIBRATION.yaml).
Dated calibration results remain evidence of earlier installations.

## Host transport, service, and recovery

### Native USB

- **DECIDED:** native USB 2.0 Full-Speed / USB CDC is the wired host/service transport.
- **VALIDATED:** Controller V0.1 communicates through the ESP32-S3's native onboard USB connection
  in the `USB_ONLY` validation profile.
- **DECIDED:** GPIO19 = USB D- and GPIO20 = USB D+.
- **SUPERSEDED:** the historical use of GPIO19/GPIO20 as a Jetson UART.
- The higher-level command/telemetry protocol over CDC remains **TO_DESIGN**.

An existing external four-pin connector carries GPIO19, GPIO20, ESP32 GND, and an unconnected 5 V
position. It is **VALIDATED** 2026-09-24 as a USB-data/service connector: native enumeration, CDC,
and the `esptool` reset/flash-identification handshake were all confirmed through it alone, with
the onboard USB-C disconnected. Because host VBUS is intentionally not wired, it does not power the
ESP32 on its own.

### Update policy

- **DECIDED:** Wi-Fi/OTA is the normal future firmware-update path.
- **IMPLEMENTED / TO_TEST (V3, on `main` since PR-2; offline qualified 2026-10-04):** one core-0 worker owns
  radio and standard-NVS network config; Controller copies snapshots. Two profiles share
  one STA, with protected recovery AP, offline portal, bounded auth/CSRF requests and
  test-before-commit. Calibration storage remains in `matdog_nvs`. HWCDC session proof
  is unavailable, so modem sleep stays OFF. RF/jitter/NVS power-loss acceptance is TO_TEST.
- **DECIDED:** native USB CDC/USB-C remains available for wired service and recovery.
- **IMPLEMENTED / TO_TEST:** optional per-device TLS protects STA OTA transport; the
  existing nonce/HMAC, authority inhibit and inactive-slot writer are retained. HTTP OTA
  is refused. Default/final ingest remains 0. Remote reboot is BLOCKED/unimplemented,
  TLS heap/handshake measurements and OTA rollback are TO_TEST. This does not authorize
  any deployment. The 2026-10-04 wording about a "provisional calibration persistence base" is
  historical: Calibration Persistence V1 is on `main`, its hardware acceptance is BLOCKED and
  `RESTORE` is NOT_IMPLEMENTED.
- OTA must never remove or make wired recovery dependent on a working application image.
- Controller V0.1's application-partition USB flashing procedure is not a Wi-Fi/OTA
  implementation.

Detailed service/update semantics belong to the
[Controller README](../../05_Firmware/MATDOG_Controller/README.md).

## Power and wake contract

```text
battery B+
   -> DALY-protected power domain
   -> 5 V step-down
   -> ESP32-S3 / logic

system return = DALY P-
never use B- as the protected-load return

bistable pushbutton under the MATDOG logo
   -> DALY KEY directly
   -> no ESP32 GPIO
```

The KEY is configured and, as of 2026-09-24, a **validated power-off** for the robot as built with
no charger and no USB connected. The `0x81` register map (from DALY BMSTool V1.14.79) is
live-verified: on 2026-09-19 the KEY logic read `0x0055` (DISABLED), which explained the G3
finding, and the single guarded write `@BMS KEY SET DISCHARGE CONFIRM` set it **once** to `0x005A`
(DISCHARGE), acknowledged and read back. KEY therefore switches the **discharge MOS only**; the
charge MOS stays independent and normally ON, and KEY must never be mapped to it. The follow-on
physical test was inconclusive on 2026-09-19 because of a hardware `B-`/`P-` bypass (TECNOIOT
`VIN-` on raw `B-`); that bypass is now corrected, and the post-rewire power gate passed live on
2026-09-24 — KEY OFF measured 0 V on every protected rail. A connected charger still backfeeds the
`B+`/`P-` bus independent of KEY state, so the fused disconnect remains the trusted isolation
whenever a charger may be present. Power domains, states and charging are owned by
[`04_Electronics/MATDOG_POWER_STATES_AND_CHARGING.md`](../../04_Electronics/MATDOG_POWER_STATES_AND_CHARGING.md).

The Controller cannot be the primary wake source because it is powered downstream of the DALY
protected domain. The hardware button is the primary ON/OFF/wake interface. Electronics owns the
detailed implementation record and validation state.

## Validation boundary

### VALIDATED

- Direct ESP32-S3 operation and ownership of the ST3215 bus in the frozen bench campaigns.
- Bench QC and provisioning of all 17 allocated units.
- Controller V0.1 boot, USB CDC, live BNO085 acquisition, viewer-compatible output,
  expected-offline classification, and soak under `USB_ONLY`.

### VALIDATED no-motion in ROBOT_POWERED (G3 / G3.1, 2026-09-18)

- Read-only DALY decode/polling.
- LED-ring module and anti-back-power behavior.
- Servo scan/read diagnostics.
- Independent readback classification after `@SERVO SAFE_OFF`.
- Multi-module health and power-state baseline.
- **The `ROBOT_POWERED` hardware profile itself** (2026-09-16, gate G2): one profile authority with
  profile-derived module expectations, the canonical-17 / expected-now-13 / absent-by-design-4
  servo population model, structured census classification, and the build-manifest flash-profile
  provenance gate. Validated no-motion on the powered robot, together with a Controller loop that
  does not depend on USB CDC host presence (G3.1). Evidence in
  [`VALIDATION.md`](../../05_Firmware/MATDOG_Controller/VALIDATION.md).

### OPEN

- **Charging beyond the one attended manual session** — **FUTURE / OPEN.** DALY `KEY` as a robot
  power-off is now **VERIFIED** (2026-09-24, post-rewire power gate A–E, PASS — see
  [`04_Electronics/MATDOG_POWER_STATES_AND_CHARGING.md`](../../04_Electronics/MATDOG_POWER_STATES_AND_CHARGING.md)),
  but that verification holds only with no charger connected: a connected charger backfeeds the
  `B+`/`P-` bus directly, independent of KEY state (live-verified 2026-09-22/23 + 2026-09-24).
  Autonomous dock/contact hardware, reverse-polarity protection, unattended charge
  acceptance/termination and future Jetson charging behaviour remain **FUTURE**, with no hardware
  evidence beyond the one manual session. Next steps are owned by the
  [root snapshot](../../README.md#where-we-are-and-the-next-gate).

## Embedded MATDOG Web UI / Control & Service Dashboard

**DECIDED — permanent architecture. Implementation is staged and safety-gated; none of it exists
in the firmware today.**

MATDOG shall host a permanent responsive Web UI served by the ESP32-S3 and rendered by the browser
of a phone, tablet, the ASUS workstation or a future Jetson. This supersedes the narrower idea of
using Wi-Fi only for OTA and telemetry. It is MATDOG's low-level human interface for the robot
lifecycle, not merely an IMU debug page.

The ESP32-S3 serves static assets, exposes bounded telemetry, and accepts semantic commands through
the same Controller service layer used by USB/host transports. The browser performs layout,
interaction, WebGL rendering and interpolation between telemetry updates. **No 3D computation
belongs on the ESP32-S3.**

Progressive functional target:

```text
Overview / system health        Calibration            Body Pose
BNO085 3D viewer                Service / Provisioning Single Leg XYZ
Battery / DALY                  QC                     Manual Teleoperation
Servo census / telemetry        OTA                    Gait Selection
Diagnostics / Maintenance       Joint Test             Preset Actions
                                                       Stabilization
```

### Mandatory command path

Every command origin — USB CDC, Web, or a future host — converges on one safety and ownership
model. There is exactly one semantic Controller implementation behind all of them.

```text
Browser
  -> Web/API transport
  -> CommandRouter
  -> Controller Service Layer
  -> OperatingMode / ActuatorAuthority
  -> functional subsystem / Safe Actuator
  -> ServoBus
```

**IMPLEMENTED:** `ActuatorAuthority` exists as `src/core/ActuatorAuthority.*` — one central
arbiter, at most one write-capable owner at a time, `NONE` at boot, orthogonal to
`OperatingMode`. Two properties of it are permanent and enforced by
[`static_audit.py`](../../05_Firmware/MATDOG_Controller/scripts/static_audit.py):

```text
SAFE_OFF is never arbitrated                     PERMANENT
a second authority owner/instance                FORBIDDEN
a cached copy of the authority state             FORBIDDEN
an OTA/update entry in the actuator owner enum   FORBIDDEN
```

An activity that is not an actuator user but must exclude all of them — firmware update is the
first — takes an **exclusivity inhibit** on the same arbiter rather than a fake ownership. The
inhibit is granted only from `NONE`, and because the check and the hold are one call there is no
window in which an owner could appear between them.

### Forbidden architectures

These are permanent prohibitions, enforced by review and by
[`static_audit.py`](../../05_Firmware/MATDOG_Controller/scripts/static_audit.py), which already
fails the build if a translation unit references both network transport symbols and servo
primitives:

```text
Browser -> ServoBus                              FORBIDDEN
Browser -> raw GoalPosition                      FORBIDDEN
Browser -> arbitrary servo register/EEPROM write FORBIDDEN
network callback -> direct actuator primitive    FORBIDDEN
transport parser -> duplicate hardware path      FORBIDDEN
```

The permanent rule is `network callback != servo command authority`. Network tasks may parse,
authenticate, queue high-level commands and expose telemetry. They may not call servo-write
primitives.

### Telemetry snapshot model

The Web UI must never query physical hardware in response to a browser refresh, REST request or
WebSocket message. Acquisition rate and browser render rate are independent:

```text
hardware acquisition -> subsystem state -> Controller-owned telemetry snapshot
                     -> transport adapters -> USB / Web UI / future host
```

G2 established the first concrete instance of this: `ServoCensus` holds a structured, copyable
`CensusResult` with no `Serial` dependency, and `CommandRouter` only formats it. A future Web
adapter renders the same result without re-scanning the bus.

### Continuous command lease / deadman

A browser joystick must never create an indefinite sticky velocity command. Continuous commands
require a **firmware-side** lease/deadman — not JavaScript:

```text
control held      -> periodic semantic command + sequence/timestamp
                  -> Controller accepts while the lease is fresh

Wi-Fi drop / browser close / phone sleep / tab suspended /
stale sequence / expired heartbeat / session loss
                  -> command authority expires
                  -> Controller executes the defined safe-stop policy
```

Timeout values are not frozen here; they require real timing measurements first.

### Resource isolation and authorization

Realtime control has priority over the web subsystem: non-blocking networking, bounded client
count, bounded queues, no unbounded allocation in hot paths, compressed static assets sized against
the real partition layout. Network failure must not starve `ServoBus`, BNO085, DALY or motion.

Once the dashboard can command the robot, browser access is a control surface. It requires session
identity, explicit service/calibration authorization, command-origin tracking, transaction IDs,
rejection of stale/replayed continuous commands, and read-only versus write-capable separation.
**Network presence alone never grants provisioning, calibration or motion authority.**

### Reference research boundary

XGO Lite and Yahboom DOGZILLA-Lite are used as **control-surface and operator-contract references
only**. MATDOG must never import their joint/servo limits, body geometry, translation ranges, gait
tuning constants or joint-zero definitions. MATDOG uses its own URDF, calibration, hardware profile,
actuator limits and safety envelope.

```text
COPY THE CONTROL-SURFACE CONCEPTS
DO NOT COPY ROBOT-SPECIFIC NUMBERS OR HIDDEN MOTION ASSUMPTIONS
```

### Relationship to the existing engineering viewer

The host-side BNO085 full-body viewer under `06_Software/Matdog_Core/viewer/` is an engineering
tool and is **not** the embedded dashboard. Both are kept: the ESP32 dashboard for status, mobile
access, maintenance, calibration, service and OTA; the ASUS/Jetson tools for high-rate logging,
plots, replay, ROS 2, RViz/MoveIt and camera/AI visualization. Low-level maintenance and
calibration must never depend on Jetson availability.

### Staging

UI gate sequence and per-gate criteria live in
[`DEVELOPMENT_GATES.md`](../../05_Firmware/MATDOG_Controller/DEVELOPMENT_GATES.md#embedded-web-ui-gates).
Software-only UI scaffolding may be prepared early, but **write-capable controls remain disabled
until the corresponding firmware gate passes**, and the UI derives its enable/disable state from
authoritative Controller state.

## Frozen tools and calibration oracle

The following ST3215 tools are **FROZEN** immutable evidence:

- Bench QC V6.1
- Source Signature Survey V1
- Provisioner V6

They remain qualification instruments, not editable Controller modules. Equivalent future
maintenance/service features must be integrated without rewriting their source or historical
evidence.

The Full Leg Calibrator V1 tree is preserved as an oracle/evidence source under the annotated tag
`archive/2026-08-29/full-leg-calibrator-v1-h0` -> `15f3fb8f378e6cadf6bc479bfcaca2947741c9fd`. It was
archived 2026-09-18 from the former branch `matdog/full-leg-calibrator-v1`, which no longer exists;
the tag, not a branch, is the preservation mechanism. It is not the final runtime architecture.
Selected calibration-engine, safety, and evidence logic may be migrated later into the permanent
Controller; the tag must not be moved or deleted, and the tree must not be merged wholesale for
that purpose.

## Repository responsibilities

| Location | Responsibility |
|---|---|
| `MattRobotics/robot-dog` | sole active MATDOG engineering repository |
| `README.md` | current project/physical snapshot and immediate milestone |
| `01_Docs/02_Architecture/ARCHITECTURE.md` | architecture contracts and target direction |
| `01_Docs/02_Architecture/ROADMAP.md` | development sequence, dependencies, and current position |
| `05_Firmware/MATDOG_Controller/DEVELOPMENT_GATES.md` | per-gate entry conditions and pass/fail criteria |
| `04_Electronics/README.md` | power, wiring, connectors, and their validation state |
| `05_Firmware/MATDOG_Controller/` | permanent Controller firmware, design, and validation |
| `05_Firmware/ST3215_Bench_Tools/` | frozen qualification tools |
| `06_Software/Matdog_Core/` | robot-specific configuration, calibration, geometry, kinematics, and host tools |
| `09_Logs/` | evidence, decisions, chronological records, and historical archives |
| `MattRobotics/norma-core` | **Retired**: former upstream/reference fork, archived and then deleted from GitHub on 2026-12-15 (repository consolidation); no MATDOG ownership. MATDOG-relevant commits are kept as bundles in [`09_Logs/Historical/NormaCore_MATDOG_Archive/`](../../09_Logs/Historical/NormaCore_MATDOG_Archive/README.md); unbundling them needs the fork history (see [`EXTERNAL_ARCHIVES.md`](../../09_Logs/EXTERNAL_ARCHIVES.md)) |

## Superseded architecture

The Station-mediated runtime, Waveshare-as-production-driver path, GPIO19/20 Jetson UART, and
Generic V25 as the immediate project milestone are **SUPERSEDED**. Their evidence remains
**HISTORICAL** under [`09_Logs/Historical/`](../../09_Logs/Historical/README.md) and dated logs.

[`CURRENT_STATE.md`](CURRENT_STATE.md) is retained only as a compatibility tombstone. It is not a
third source of current truth.

## Development order

The development sequence, its hard dependencies and the current position are owned by
[`ROADMAP.md`](ROADMAP.md). The per-gate entry conditions, allowed/forbidden operations and pass
criteria are owned by
[`DEVELOPMENT_GATES.md`](../../05_Firmware/MATDOG_Controller/DEVELOPMENT_GATES.md).

They are deliberately not restated here: this document owns *contracts*, not *sequence*. No
document may authorize a hardware stage — only an explicit operator authorization for that
specific session can.


## MATDOG release session supervision — 2026-10-03

The host native calibration runner optionally consumes complete DALY telemetry
blocks from the existing USB connection and fails closed on low voltage, alarms,
communication failure, invalid topology or stale data. It does not access the
DALY/ST3215 UART directly or open a concurrent USB reader. Firmware safety remains
the authority for actuator current/thermal/position/time limits. Release-stage
scripts pin the installed application commit independently from host/documentation
commits. Calibration success, exact NVS ACK and a real subsequent boot gate
documentation and isolated main integration. Initial pose after shutdown remains
a separate mechanical admission requirement; RAM recovery witness is never
reconstructed from logs. No automatic boot movement or motion authorization is added.

### Future Jetson network handover contract — V3

No automatic radio-off or peer discovery is implemented. A future USB UART host protocol
must prove a trusted service session with explicit lifetime, capability and freshness,
preserve a reachable recovery path, and obtain a software quiet window before network
handover. Wi-Fi failure must not affect actuator ownership. An electrical USB connection,
DTR, SOF, host ping or Jetson boot indication alone cannot authorize handover or sleep.
