# scripts
Scripts for creating header files with git commit and tag version information
and to create binaries for stm32 sensor firmware updates via an uSD card.

## Python environment setup
`build_firmware.py`/`create-git-info-header.py` use only the Python
standard library; `pack.py` additionally needs `toml` and `pyelftools`,
listed in `requirements.txt`. From `sw_stm32/`:

    python3 -m venv .venv
    source .venv/bin/activate   # Windows: .venv\Scripts\activate
    pip install -r scripts/requirements.txt

(Building both sides together via the repository root's
`build_firmware_all.py`? Use the root `requirements.txt` instead, which
pulls in this file plus the ESP32 side's.)

## Version information
- create-git-info-header.py inserts the git commit and tag version information
into a c header for the compile process and into the toml files which are used
to create firmware images.

## CI build without STM32CubeIDE
`ci_build.py` builds the firmware with the Arm GNU Toolchain on `PATH`
(`arm-none-eabi-gcc`), using the build settings stored in `.cproject`
(Release by default, including the per-folder optimization and warning
settings), and reports memory usage per region and compiler warnings:

    python3 scripts/ci_build.py [--config Release] [--json summary.json]

The GitHub workflow `.github/workflows/firmware-build.yml` builds every
pull request and every push to `master`, and compares memory usage with the
PR's base. In larus-breeze/sw_sensor it builds with STM32CubeIDE
(`build_firmware.py`) once the repository variable `CUBEIDE_CI` is `true`;
forks and pull requests from forks use `ci_build.py`. ST's "GNU Tools for
STM32" in STM32CubeIDE differ slightly from the Arm GNU Toolchain (for 0.7.6:
identical RAM sections, flash about 0.6% smaller), so these images are named
`-armgnu`. `ci_summary.py` writes the memory and warning summary for both.

Each run uploads test images named after the commit (`GIT_COMMIT_HASH`):
`larus_sensor_stm32-<sha>.bin` (SD card or web UI), `.elf`, and
`larus_sensor_esp32-<sha>.bin` with its two initial-flash images. They are
not releases. A fork can test the STM32CubeIDE build with its own copy of
the image: set `CUBEIDE_CI` to `true` and `CUBEIDE_IMAGE` to the image.

## Stack usage check
`check_stack_usage.py` computes the worst-case stack usage of tasks from the
call graphs gcc writes with `-fcallgraph-info=su` (`ci_build.py
--callgraph`) and compares it with the size of each task's stack buffer in
the ELF file. The CI build runs it after `ci_build.py` and fails if less
than 512 bytes would stay free (#331):

    python3 scripts/ci_build.py --callgraph
    python3 scripts/check_stack_usage.py Release-ci

Checked tasks are listed in `TASKS` (so far the uSD task). The analysis
cannot see calls through function pointers and virtual functions; the
FatFs disk driver calls are added by hand (`INDIRECT_CALLS`), other
indirect calls and functions without stack information (libc, libgcc) are
listed in the output. The host test `tests/stack_usage` checks the script
itself.

## Start-up test in Renode
renode_smoke_test.py starts the firmware in the
[Renode](https://renode.io) emulator (STM32F4 platform plus CCM RAM,
tests/renode/larus.repl) and checks it after a few seconds of emulated time:
no fault (CFSR, HFSR), the scheduler runs, the GNSS task exists and no crash
report of an exception or the watchdog was saved. The CI runs it on the Arm
GNU build. It needs Renode and arm-none-eabi-nm:

    python3 scripts/renode_smoke_test.py --renode ~/renode/renode Release/sw_sensor.elf

The configuration in the EEPROM area comes from make_eeprom_image.py: all
parameters with their defaults from persistent_data.cpp, GNSS type M9N
(--gnss changes it). Renode does not emulate the sensors, GNSS receiver, SD
card and Bluetooth module, so this test only finds faults the start-up hits
without them; an assertion in one of their drivers is only reported.

## Building the firmware
- Either build it in STM32CubeIDE itself (Project -> Build Project, with the
"Release" build configuration active), or headlessly from the command line
with build_firmware.py:

      python3 scripts/build_firmware.py

  This drives STM32CubeIDE's headless build mode to compile the Release
  configuration without opening the IDE - so it can't accidentally build
  against whatever configuration (e.g. Debug) the IDE happened to have
  selected - and then runs pack.py automatically to also produce the SD-card
  update image. Requires STM32CubeIDE
  (https://www.st.com/en/development-tools/stm32cubeide.html) to be
  installed; the headless launcher is auto-detected in common install
  locations, or pass --cubeide /path/to/stm32cubeide (or set the
  STM32CUBEIDE environment variable) to point at a non-standard one. Pass
  --legacy to also produce the LEGACY image, or --no-pack to only build and
  skip packaging. Run with --help for all options.

- Either way, make sure the *.elf binary this produces in the Release
directory is actually the one you intend to package - pack.py now warns if
it's older than 10 minutes.

- build_firmware.py checks which compiler built the ELF (its .comment
section) against `release_toolchain.txt` and stops if they differ, so a
release cannot silently be built with another STM32CubeIDE/compiler version.
For local test builds with a different STM32CubeIDE, pass
--allow-other-toolchain; such builds must not be published. At the end it
prints a "Built with ..." line for the release notes.

- build_firmware.py also mirrors the raw build output (*.elf, *.map, ...) from
the Release directory into `sw_stm32/build/` (gitignored), for symmetry with
the ESP32 side's own raw `arduino-cli` output directory (`sw_esp32/build/`).

- It also copies the *.elf as `larus_sensor_stm32_v<version>.elf` into `build/`
at the repository root (gitignored, alongside pack.py's own packaged image
below) - STM32CubeProgrammer reads *.elf natively (it extracts the loadable
segments' own addresses from the ELF itself), so this is flashable directly
over USB DFU, no separate raw *.bin needed for that path.

## Creating binaries for uSD card updates
The script pack.py creates the binary files which can be used via uSD card to
update the sensors stm32 firmware. Pass the optional parametern LEGACY to create
a firmware binary which can be used to update older sensor firmware versions.
up to 0.4.0. build_firmware.py runs this automatically after building; invoke
it directly (python3 scripts/pack.py or python3 scripts/pack.py LEGACY) to
just re-package an *.elf that's already been built.

The packaged image is written to `build/` at the repository root
(gitignored), alongside the ESP32 side's own build_firmware.py output.

