# Clasi-Template (VEX V5 + VS Code)

Simple by default, advanced when enabled. Built for VEX V5 C++ using the VEX VS Code Extension.

## Features
- Tank or arcade drive
- Odometry (IMU + tracking wheels)
- Drive-to-point / drive-to-pose / turn-to-point
- Pure Pursuit and Boomerang paths
- Motion chaining and async motions
- Auton selector (brain screen + controller)
- Live PID tuning UI
- Beginner and Advanced profiles
- Easy commands with input curves and deadzone filtering
- Path helpers (line + arc generators)

## Quick Start
1. Open `include/clasi_template/robot_config.hpp` and set your ports.
2. Pick a profile: `kBeginner` for simple commands, `kAdvanced` for full control.
3. Build and download from the VEX VS Code Extension.
4. Use the auton selector to choose a routine.

Tip: put team-specific code in `user/` to keep updates clean.

## Docs
- `docs/setup.md`
- `docs/explain.md`
- `docs/checklist.md`
- Documentation portal: [docs.clasi.app](https://docs.clasi.app) 
