# Noclip FPV Drone

**An FPV drone mod for GTA VI (PC, under larp), by NoclipFPV.**

Fly a real acro FPV quad anywhere in GTA VI, or take over the game's own race drone in the drone
races. The flight runs on [libfpv](https://github.com/hammerill/libfpv), which simulates the real
**Betaflight** firmware, with a real **Betaflight OSD** and the drone's sound. Fly with an FPV radio
(USB joystick mode) or a gamepad.

> Players: download a ready-to-use package from the **Releases** page and follow its README:
> - **Noclip FPV Drone**: keeps the game's race drone model.
> - **Noclip FPV Drone Replacement**: same mod, plus a patcher that turns the race drone into a
>   real-size 5-inch FPV quad (220 mm, 5" props).
>
> This repository is the source code.

## Features

- **Free flight** anywhere (Ctrl+F6): the quad appears on the ground under the camera.
- **Drone races**: the game's race drone gets Betaflight physics, FPV camera and OSD as soon as the
  player sits in it; armed for you during the countdown, back on the start line on a race restart.
- **libfpv physics**: real Betaflight 2025.12 (through SimITL) on its own 1 kHz thread, collisions
  with the game world, radio and gamepad read directly. Betaflight Configurator connects to
  `ws://localhost:5761`.
- **Betaflight OSD** drawn in game (Betaflight MCM fonts), or the game's own race OSD, or none.
- **Drone sound** from libfpv (motors, props, beeper).
- **One update per game frame** for a smooth camera.
- Game HUD hidden while flying (optional).
- **Internal physics** as an alternative (thrust from props / KV / cells, drag, collisions, rates
  Betaflight / Actual / KISS).
- **Inspire mode**: a DJI Inspire 3 style GPS mode (Tripod / Normal / Sport).
- **Dual OP**: record a flight, then fly a gimbal over its replay (Ronin modes, slow motion,
  Gyroflow-like smoothing).
- Every setting live in an in-game menu (Ctrl+F8), saved to a file.
- `drone_model` setting: `stock` (the game's race drone) or `5inch` (the 220 mm model of the
  Replacement version), which sets the race drone's camera distances.

## Supported versions

| | |
|---|---|
| GTA VI (PC) | build 1.0.2.1 |
| larp | tested with the CNF build, commit `67a25de` (2026-12-05), stock; other larp versions may work |

The loader checks the game build (timestamp and image size) and the bytes of every game address it
uses before loading anything. With another game build it loads nothing and larp runs as usual
(`larp\logs\noclip-loader.log` says why). It doesn't check larp's version: another larp works as
long as it loads `xinput1_4.dll` from `larp\bin`, names the game image `larp-image-*.dll` and
leaves the checked code alone (its TLS rewrites are accepted).

## Repository layout

```
crates/noclip            the mod SDK (actions, hotkeys, menu, game handles)
crates/noclip-rt         its runtime: no_std layer inside the game (OS through the game's imports)
crates/noclip-layout     game build table: addresses + signature bytes, struct offsets, link ABI
mods/larp-loader         the loader: an xinput1_4.dll proxy for larp.exe that loads larp\mods\*.dll
mods/fpv-drone           the Noclip FPV Drone mod (noclip_fpv_drone.dll)
  src/fpvlib.rs          libfpv binding (LoadLibrary + exports by name, hard-coded struct offsets)
  src/osd.rs, osd/       Betaflight OSD: a Haxe/AS3 Scaleform movie embedded in the DLL
  src/framehook.rs       per-frame update (hooks common script command handlers)
  src/gamedrone.rs       race drone takeover
  src/sim.rs             internal physics and Inspire mode
  src/gimbal.rs, flight.rs  Dual OP
  src/settings.rs, menu.rs  settings and the in-game menu
dist/noclip_fpv_drone.toml   the settings / keys file shipped to players
tools/model-patcher      the Replacement edition's model patcher (its model data is not in this repo)
```

The SDK is a GPL fork of the [VIper](https://gitlab.com/viper-mods-group/viper) SDK (commit
`e056381`), renamed, with these changes: mods run on every call of the game's handler (not on one
thread only), `MenuHandler::tick` for live menu values, `ui_extent` takes the largest view,
`step_again()` and the `INVOKING` counter. The link ABI is unchanged (`VIPER_LINK`,
`viper_input_hook`, `[viper]` config section).

## Build

Needs Rust (stable) with the Windows MSVC target. It cross-builds from Linux or Windows: the DLLs
link with `rust-lld`, no Visual Studio needed.
`build-config.toml` in each crate sets the target and the linker flags (freestanding DLL, no CRT).

```
rustup target add x86_64-pc-windows-msvc

cd mods/fpv-drone
cargo build --release --config build-config.toml
# -> mods/fpv-drone/target/x86_64-pc-windows-msvc/release/noclip_fpv_drone.dll

cd ../larp-loader
cargo build --release --config build-config.toml
# -> mods/larp-loader/target/x86_64-pc-windows-msvc/release/xinput1_4.dll
```

The OSD movie `mods/fpv-drone/osd/osd.gfx` is committed. Rebuild it only when `osd/*.hx` change
(needs Haxe 4 and Python 3): `cd mods/fpv-drone/osd && ./build.sh`.

**libfpv**: not in this repository. Build `libfpv.dll` from
[hammerill/libfpv](https://github.com/hammerill/libfpv) (the release package uses commit `88b7ba0`,
a static MinGW-w64 cross build: `git submodule update --init --recursive`, then CMake with the
MinGW toolchain, tests off). The mod's struct offsets match that commit's `include/libfpv.h`.

## Model patcher (Replacement edition)

`tools/model-patcher` builds `Noclip-5inch-Patcher.exe`. It changes one 282,624-byte region of
`levels.rpf` (the race drone's `dzy200_hi` and `dzy200` bodies, which keep their size and place, so no
archive table changes). The embedded data is that region of the stock file XOR-ed with the 5-inch
version: install and removal are the same XOR, and nothing is written unless the region's SHA-256 is
exactly the stock one or exactly the 5-inch one. The data itself (`data/delta.bin`) holds the
converted CGTrader model and is not published here (see `tools/model-patcher/data/README.md`).

```
cd tools/model-patcher
cargo build --release --target x86_64-pc-windows-gnu --config build-config.toml
```

The 5-inch model was made from the game's model with OpenRAGE (scan-export / scan-import): the
CGTrader mesh cleaned, decimated and given the game's materials, uniformly scaled to 220 mm motor to
motor with props stretched to 5", both skeletons and the prop collision placements scaled, motors
recoloured, nav LEDs collapsed.

## Install (from a build)

```
larp\bin\xinput1_4.dll                         (mods/larp-loader)
larp\mods\noclip_fpv_drone.dll                 (mods/fpv-drone)
larp\mods\noclip_fpv_drone.toml                (dist/)
larp\mods\noclip-fpv-drone\libfpv\libfpv.dll   (libfpv)
```

Keys F9 and F10 belong to larp: the mod never uses them. A larp update replaces `larp\bin`: copy the
loader back after each update.

## How it works

1. `larp.exe` imports `xinput1_4.dll` and looks in `larp\bin` first, so Windows loads the loader. It
   passes every XInput call to `System32\xinput1_4.dll`.
2. The loader waits for larp to load the game image, checks the build and the bytes of every game
   address the SDK uses (larp's rewritten TLS loads are accepted), loads `larp\mods\*.dll`, fills
   each mod's link block and hooks `Cheat_ProcessPadInput`.
3. That hook only runs ~7-30 times a second under larp. While the drone is out, the mod hooks 16
   common script command handlers and runs one extra step on the first call of each game frame.
4. With libfpv, the mod reads libfpv's frame on each step and writes the pose onto its drone (free
   flight) or onto the game's race drone. libfpv's raycast callback uses the game's shape test for
   collisions. The OSD is libfpv's 16x30 character grid, drawn by the mod's Scaleform movie.

Logs: `larp\logs\noclip-loader.log`, and the mod's log (`larp\viper.log` when it is the only mod,
else `larp\mods\noclip-fpv-drone.log`).

## Credits

- **Noclip FPV Drone** and the loader: **NoclipFPV**.
- [libfpv](https://github.com/hammerill/libfpv) by hammerill, with [Betaflight](https://github.com/betaflight/betaflight).
- [VIper](https://gitlab.com/viper-mods-group/viper) SDK by the VIper mods group.

## License

**GPL-3.0-or-later** (`LICENSE`), with an **attribution term** (GPL v3 section 7(b), see
`NOTICE.md`): if you reuse, modify or redistribute this project, keep the credit
**"Noclip FPV Drone by NoclipFPV"** with a link to this repository.

GTA VI is a Rockstar Games product. This project is not affiliated with Rockstar Games, Take-Two
Interactive, larp, libfpv, Betaflight or VIper. Single player only.
