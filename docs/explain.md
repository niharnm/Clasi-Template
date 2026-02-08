# Clasi-Template: Explainability Notes

This template is designed to be simple by default and advanced when enabled. Every subsystem is small and readable.

## Beginner vs Advanced
- Beginner profile: easy commands, filtered driver input, and a minimal example set.
- Advanced profile: full odom, paths, tuning UI, and full subsystem control.
- Switch profiles in `include/clasi_template/robot_config.hpp`.

## What each subsystem does
- Drive: Converts joystick input or motion commands into motor output.
- PID: Holds proportional/integral/derivative gains and returns a control output.
- Odom: Estimates position using tracking wheels and/or IMU.
- Pure Pursuit: Follows a list of points with a lookahead target.
- Boomerang: Drives to a target pose (x, y, heading).
- Motion Chain: Runs multiple motion actions in sequence (sync or async).
- Auton Selector: Picks routines on the brain screen using controller buttons.
- Tuner: On-brain UI for live PID gain tuning.

## Easy commands (Beginner profile)
- `clasi_easy::controller_arcade` / `clasi_easy::controller_tank`
- `clasi_easy::drive_forward` / `clasi_easy::turn_deg`
- `clasi_easy::go_to` / `clasi_easy::go_to_pose`

## Path helpers (Advanced profile)
- `clasi::make_line` to generate straight-line paths
- `clasi::make_arc` to generate curved paths

## Why it is student-centered
- Configuration is centralized in `include/clasi_template/robot_config.hpp`.
- Each subsystem is small enough to read in one sitting.
- All advanced features are opt-in, not hidden.

## Suggested learning path
1. Drive arcade/tank in `src/main.cpp`.
2. Change port numbers and wheel sizes in `robot_config.hpp`.
3. Run the drive-to-point autonomous.
4. Enable pure pursuit and tune lookahead.
5. Use the PID tuner to understand how gains affect behavior.
