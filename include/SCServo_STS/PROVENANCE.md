# Provenance — Changes from Upstream

This directory is a trimmed vendored copy (STS/SMS and HLS) of
[adityakamath/SCServo_Linux](https://github.com/adityakamath/SCServo_Linux),
embedded directly in `feetech_hardware_interface` (not a git submodule). It
exists purely to build the `SCServo` static library that
`feetech_hardware_interface` links against for Feetech STS- and HLS-series servo control. This SDK also supports SMS-series servos, which are protocol-identical to STS-series, so the `SMS_STS` class is used for both families. However SMS-series servos haven't been tested in this project.

For the full multi-protocol SDK (SCSCL and SCS0009 support as well),
documentation, and example programs, see the upstream repository:

- Upstream README: https://github.com/adityakamath/SCServo_Linux/blob/main/README.md
- Upstream docs: https://github.com/adityakamath/SCServo_Linux/tree/main/docs

## What changed from upstream

### 1. Not a git submodule

Vendored as plain source files instead of a git submodule, so
`feetech_hardware_interface` builds without needing `git submodule update --init`.

### 2. Non-STS servo families removed

Upstream supports four servo protocol families (SMS/STS, SCSCL, HLSCL,
SCS0009) through a shared `SCS`/`SCSerial` base and separate application-layer
classes. Only the STS and HLS code is needed here, so the rest was removed:

- **Removed headers:** `SCSCL.h`, `SCS0009.h`
- **Removed sources:** `SCSCL.cpp`, `SCS0009.cpp`
- **Kept:** `SCS`/`SCSerial` (shared base), `SMS_STS` (the STS application-layer
  class — see note below on naming), `HLSCL` (copied unchanged from upstream; the driver
  takes its HLS register numbers from it and does the I/O through `SMS_STS`), and shared utilities (`INST.h`,
  `ServoErrors.h`, `ServoUtils.h`, `SyncWriteBuffer.h`)
- `SCServo.h` (the master include) pulls in `SMS_STS.h` and `HLSCL.h`
- `CMakeLists.txt` source/header lists trimmed to match
- Doc comments in shared headers (`INST.h`, `SCS.h`, `SCSerial.h`,
  `ServoUtils.h`, `SyncWriteBuffer.h`) that referenced the removed
  `SCSCL` class were rewritten, not just stripped, so the
  surrounding sentences still read correctly

### 3. Class kept as `SMS_STS` (not renamed to `STS`)

Upstream's `SMS_STS` class and `SMS_STS_*` register macros cover both SMS and
STS series servos identically — same protocol, no separate code paths, the
name just historically covers both. An earlier pass in this fork renamed the
class to `STS`, but since there's no actual SMS/STS code split to trim, that
rename was reverted: the class, file names (`SMS_STS.h`/`SMS_STS.cpp`), include
guard, and all `SMS_STS_*` register macros match upstream exactly, unmodified.

`feetech_hardware_interface`'s own hardware interface code
(`feetech_hardware_interface.hpp`/`.cpp`) uses this class as-is: `#include
<scservo/SMS_STS.h>`, `std::shared_ptr<SMS_STS>`, and `SMS_STS_*` register
constants.

### 4. Examples removed

Upstream ships example programs per protocol family (`examples/SMS_STS/`,
`examples/sandbox/`, etc.). This vendored copy only needs to build the
`SCServo` library for linking, so `examples/` was removed entirely. See the
upstream repo for example programs.

### 5. Repo-level tooling removed

These belong to the upstream repo's own CI/dev workflow, not to
`feetech_hardware_interface` (which has its own equivalents at the package root):

- `.clang-format`, `.clang-tidy`, `.pre-commit-config.yaml`, `.gitignore`
- `.github/` (CI workflows)
- `cmake/` and the associated CMake package-export/install machinery in
  `CMakeLists.txt` (`SCServoConfig.cmake.in`, `install(EXPORT ...)`, etc.) —
  unused here since this is built via `add_subdirectory()`, never
  `find_package(SCServo)`
- `LICENSE` — see `feetech_hardware_interface`'s own license instead
- `docs/` and `README.md` — see the upstream links at the top of this file

### 6. Build artifact cleanup

Upstream's git history had ~39 compiled example binaries and a stray
`.gitmodules` (referencing an unrelated, never-tracked `build/extern/nanobind`
Python-bindings experiment) accidentally committed. Neither was carried into
this vendored copy.

## What did *not* change

The actual servo protocol implementation — packet construction, checksums,
register maps, read/write/sync-write logic, and the non-STS protocol families
are untouched. `SCS.cpp` and `SCSerial.cpp` are byte-for-byte identical to
upstream. `SCS.h` and `SCSerial.h` only have doc-comment edits (removing
references to the deleted `SCSCL`/`HLSCL` classes, see §2) — no functional
change.

## Ahead of upstream

Several files here are newer than upstream, so do not overwrite them with upstream copies:
`SCSerial` has Windows serial support, `SCS.h` has default member initializers, and
`SMS_STS` has the EEPROM helpers below. From upstream, `WriteAcc`/`ReadAcc`, `INST_OFS_CAL`
and `HLSCL` were added (2026-12).

## STS-only helper additions

`SMS_STS.h` and `SMS_STS.cpp` now include explicit EEPROM helper pairs for the
STS-series tuning registers used by `feetech_hardware_interface`:

- `WritePCoef` / `ReadPCoef`
- `WriteDCoef` / `ReadDCoef`
- `WriteICoef` / `ReadICoef`
- `WriteProtectionCurrent` / `ReadProtectionCurrent`
- `WriteMinAngleLimit` / `ReadMinAngleLimit` (addr 9) and `WriteMaxAngleLimit` / `ReadMaxAngleLimit` (addr 11)
- `WriteOverloadTorque` / `ReadOverloadTorque`
- `WriteReturnDelay` / `ReadReturnDelay`
- `WriteDeadband` / `ReadDeadband`
- `WriteMovingThreshold` / `ReadMovingThreshold` (addr 80)
- `WriteDTS` / `ReadDTS` (addr 81)
- `WriteVkMs` / `ReadVkMs` (addr 82)
- `WriteVMin` / `ReadVMin` (addr 83)
- `WriteVMax` / `ReadVMax` (addr 84)
- `WriteAMax` / `ReadAMax` (addr 85)
- `WriteKAcc` / `ReadKAcc` (addr 86)

These helpers encapsulate the unlock/write/lock EEPROM sequence inside the SDK
and are intended for the STS-series path only. The vendored copy remains a
structural trim (fewer servo families, no examples, no repo tooling), not a
functional fork of the broader SCServo protocol stack.

Registers 80 (`WriteMovingThreshold`/`ReadMovingThreshold`), 82
(`WriteVkMs`/`ReadVkMs`), and 83 (`WriteVMin`/`ReadVMin`) were added on top of
the existing 81/84/85/86 tuning block, sourced from community firmware
reverse-engineering rather than a Feetech datasheet - see
[sts3215-firmware](https://github.com/0o8o0-blip/sts3215-firmware). Their
semantics are inferred, not vendor-documented, and may vary by firmware
version. These three were added upstream in
[adityakamath/SCServo_Linux](https://github.com/adityakamath/SCServo_Linux) in
the same change, keeping this vendored copy aligned per this file's own
stated goal (§ intro).
