# `scripts/screw_controller.py`

Source: [scripts/screw_controller.py](../../scripts/screw_controller.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

A manual "hand on the screw", used without the robot. It asks the plugin to turn the screw at a speed. When the
screw is holding still it lets go (sends NaN), so the thread friction holds it.

- **In:** `/screw/command`, which accepts:
  - `MOVE IN`
  - `MOVE OUT`
  - `ROTATE CLOCKWISE`
  - `ROTATE ANTICLOCKWISE`
  - `STOP`
  - `SET POSITION <m>`
- **Also in:** `/screw/joint_states`.
- **Out:** `/screw/drive_vel` and `/screw/state` (5 Hz).

| Method | What it does |
|---|---|
| `__init__()` | Parameters: pitch, speed, acceleration, travel limits and tolerance. Publishers, subscriptions and timers. |
| `on_joints(m)` | Stores the slide position, spin angle and spin speed. |
| `on_command(m)` | Parses the command into a mode: MOVE with a direction, STOP, or GOAL with a target clamped to the travel range. |
| `tick()` | Speed profile. **MOVE:** brakes before the end of travel. **GOAL:** slows down onto the target, then HOLD. Ramps the speed by the acceleration and publishes the spin speed, or NaN in HOLD. |
| `report()` | Publishes the mode, position, angle, turns, speed and goal. |
| `main()` | Spins the node. |
