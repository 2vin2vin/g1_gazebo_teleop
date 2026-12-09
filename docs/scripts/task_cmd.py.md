# `scripts/task_cmd.py`

Source: [scripts/task_cmd.py](../../scripts/task_cmd.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

| Function | What it does |
|---|---|
| `main()` | Joins the arguments into a command. Waits for the task's subscriber and publishes the command on `/task/command`, then prints the latest `/task/state`. With `STATUS`, it only prints the state. |
