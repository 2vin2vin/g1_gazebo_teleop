# `scripts/g1_hand_controller.py`

Source: [scripts/g1_hand_controller.py](../../scripts/g1_hand_controller.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

A standalone helper for opening and closing **both** hands: send `open` or `close` on `/g1/hand_command`.

| Method | What it does |
|---|---|
| `__init__()` | Creates one publisher per finger and opens the hands. |
| `publish_positions(positions)` | Sends the finger angles. |
| `command_callback(msg)` | `open` → `FINGER_OPEN`, `close` → `FINGER_CLOSED`. |
| `main()` | Spins the node. |

> Don't run it during the task: it publishes to the same right-hand finger topics as `power_tool_task.py`.
