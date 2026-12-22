# `scripts/screw_controller.py`

Source: [scripts/screw_controller.py](../../scripts/screw_controller.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

A manual "hand on a bolt" of the flange, used without the robot. It asks the plugin to turn the selected bolt at a
speed. When the bolt is holding still it lets go (sends NaN), so the thread friction holds it.

- **In:** `/screw/command`, which accepts:
  - `BOLT <id>`: select the bolt (the one beside ArUco marker `<id>`); may prefix a command, e.g. `BOLT 2 MOVE IN`
  - `MOVE IN` (tighten)
  - `MOVE OUT` (loosen)
  - `ROTATE CLOCKWISE`
  - `ROTATE ANTICLOCKWISE`
  - `STOP`
  - `SET POSITION <m>` (0 = tight, − = head that far out; travel −0.020 to 0)
- **Also in:** `/screw/joint_states` (all bolts' `bolt_<k>_slide_joint` / `bolt_<k>_spin_joint`).
- **Out:** `/screw/drive_vel`, `/screw/drive_bolt` (the selected bolt) and `/screw/state` (5 Hz).

| Method | What it does |
|---|---|
| `joint_names(bolt)` | The slide and spin joint names of a bolt. |
| `__init__()` | Parameters: pitch (2.5 mm), speed, acceleration, travel limits, tolerance and the starting bolt. Publishers, subscriptions and timers. |
| `on_joints(m)` | Stores the selected bolt's slide position, spin angle and spin speed. |
| `on_command(m)` | `BOLT <id>` selects a bolt (letting go of the previous one). The rest parses into a mode: MOVE with a direction, STOP, or GOAL with a target clamped to the travel range. |
| `tick()` | Speed profile. **MOVE:** brakes before the end of travel. **GOAL:** slows down onto the target, then HOLD. Ramps the speed by the acceleration and publishes the bolt id and the spin speed, or NaN in HOLD. |
| `report()` | Publishes the bolt, mode, position, angle, turns, speed and goal. |
| `main()` | Spins the node. |
