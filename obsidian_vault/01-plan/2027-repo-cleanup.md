# 2027 repo cleanup

Prepared December 4, 2026 from Al's direction. Planning only: no repository
creation, production renaming, archival moves or Tractor01 migration authorized
by this document.

## Goal

Create https://github.com/jones2126/tractor2027 as the small, understandable
production repository for 2027. Copy only the actual production stack, its required
dependencies, essential installation and verification tools, and the latest
usable mission packages. Switch Tractor01 after verification. Keep tractor2025
as the historical source of code, experiments, field evidence and provenance;
do not copy its accumulated history and obsolete files into the new repository.

Minimum means a complete working system with little clutter, not merely a short
list of entry-point scripts. Older-looking imported files may still be essential.

## Proposed filename convention for the future AGENTS.md

When production code is enhanced, give the revised file the date of the change
in its filename, for example `pure_pursuit_controller_20270115.py`. Move the
superseded file into a named `archive/` subfolder. Keep only the current version
in the production folder. Use the actual change date, not a guessed commissioning
date. A changed file is not automatically field validated.

For every rename, update imports, service commands, launchers, firmware build
selection, tests, documentation and mission provenance checks together. Trace
dynamic imports, inherited modules and relative assets as well as ordinary
imports. Do not leave compatibility stubs to hide incomplete migration. An
archived version must not remain an unnoticed production dependency. Record
old/new paths and hashes; preserve historical mission manifests unchanged.

Al requested this convention for future documentation, but asked not to change
AGENTS.md or production filenames now. The existing policy permits stable names
with dated headers; that difference must be explicitly reconciled when the new
convention is adopted. Use legal Python module names with underscores, not
hyphens, for imported modules. Keep service names readable and update their
dated source targets deliberately.

The initial tractor2027 import should exclude obsolete versions. Future archives
can hold versions superseded after that import; older history stays in tractor2025.

## Step 1 — establish and freeze the minimum production inventory

Inspect the installed Tractor01 units, drop-ins, processes, device owners and
launch commands. Compare them with GitHub main and the local checkout. Resolve
differences explicitly: the newest file is not necessarily the installed file.
Record the source commit, file hashes, deployment state and field-validation
state in a migration manifest.

Start from these roles, then trace every required dependency and asset:

| Role | Include when verified as required |
|---|---|
| Position service | GNSS/RTCM, IMU and wheel acquisition, pose calculations, protocols and calibration |
| Teensy communication and safety | Sole serial bridge, internal safety checks, command protocol and lease handling |
| Pure Pursuit | Current controller, proposal transport, route loading and recovery dependencies |
| Handheld | Production phone server, inherited modules, HTML/JavaScript and recovery configuration |
| Low-level firmware | Commissioned Teensy 4.1 source/build configuration and deployed encoder firmware/build configuration |
| Recording | Continuous recorder, IPC, schemas, rotation, integrity verification and daily collection/export |
| Dashboard and voice | Actual mission dashboard, browser assets and required voice components |
| Startup and readiness | Current units, drop-ins, installers, preflight and targeted encoder recovery |
| Power monitoring | Current pilog source, timer/service and boot notification handling |
| Operating context | Concise AGENTS.md, architecture/startup diagrams, hardware identities, ports and field procedures |
| Verification | Tests covering safety decisions, acquisition, recording integrity, startup and mission loading |

Retain reviewed encoder scales and necessary configuration schemas. Provision
credentials, phone keys and TLS private keys separately; do not commit them.
Document OS packages, Python/PlatformIO versions, udev rules, permissions and
external router/base dependencies. Include relevant non-Python runtime assets.

Exclude raw field logs, generated replay HTML, downloaded archives, build caches,
old controller/dashboard variants, retired NRF code and unrelated hardware
experiments. Keep links to the original evidence instead. Necessary production
files currently under `testing/` must be identified by actual use and migrated
with their callers, rather than excluded because of their folder name.

## Step 2 — create the repository and verify it independently

1. Create tractor2027 with the intended GitHub visibility and a fresh history.
2. Copy the reviewed inventory from a recorded tractor2025 commit. Include an
   origin manifest with original path, original hash, destination and reason.
3. Arrange a small production tree, separate setup/tools/tests, and a mission
   folder. Adopt the agreed date naming convention consistently; update all
   references rather than copying the old folder clutter.
4. Write a concise README, deployment/rollback procedure and AGENTS.md describing
   the actual stack and agreed behavior. Document duplicate GNSS ports, startup
   waits, telemetry location, preflight, mission start and shutdown collection.
5. Verify from a clean checkout that imports, builds, tests, startup configuration
   and mission loading work without reaching into tractor2025. Preserve intended
   behavior during migration; do not combine cleanup with controller tuning or
   new safety-policy changes.

### Latest missions require review, not automatic promotion

Retain only selected current packages with their route, audit/calibration,
manifest, instructions and provenance. Separate approved usable packages from
diagnostic or unvalidated candidates.

The December 2 boundary contains an exact forward direction reversal at file
waypoint 1908, progress 380.856855 m. Do not label that package ready merely
because it was the latest run. Preserve its source/evidence in tractor2025 and
link the focused review. A replacement requires a continuous feasible connector,
reviewed reference geometry, actual available space and swept clearance. Raising
the corridor threshold does not repair the reversal. Record approval and test
status for whichever mission is selected for tractor2027.

## Step 3 — switch Tractor01 with an explicit rollback

Before installation, archive and independently verify the current configuration
and relevant field evidence. Retain the existing checkout for rollback. Prepare
the new checkout separately; never run two competing serial owners or recorders.

While parked, engine off, blades off and handheld Pause, install reviewed units
pointing to the new checkout. Check every absolute path, alias, working directory,
runtime directory, device permission and external configuration. Preserve
`/home/al/field_logs/YYYY-MM-DD/` outside Git. A Git remote change alone does not
update installed service paths.

Verify stationary startup and cold boot: local handheld availability without
internet, sensor readiness, automatic recording, power logging, notices and
preflight. Confirm the five-second time-only AUTO phone-loss policy starts at
boot without per-mission activation. Keep experimental navigation activation
distinct unless separately promoted to production. Confirm fresh effective
settings rather than relying only on documentation.

Then perform separately approved Manual and supervised AUTO checks using a
reviewed feasible mission. Collect and verify logs. On failure, stop new owners
and restore the recorded old units/checkout. Keep tractor2025 available until
the new stack passes the agreed acceptance checks; do not delete historical
evidence as part of this migration.

## Completion criteria

- New checkout is self-contained and contains one identifiable current version
  per production role plus required dependencies.
- Local tractor2027, GitHub and the installed Tractor01 revision are identified
  and consistent; installed units are checked separately from Git status.
- Production behavior and safety policies are documented, tested and verified
  at startup; no silent field-package overrides contradict them.
- Latest selected mission has explicit geometry, approval and validation status.
- Daily evidence capture/export works, rollback is documented, and Al can find
  the active scripts and operating instructions without searching old variants.
