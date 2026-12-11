# Commands

Every command, each in its own section: what it does, when to use it, what you'll see, and an example.

[Docs index](README.md)

- [1. One-time setup](#1-one-time-setup)
- [2. Start the simulation](#2-start-the-simulation)
- [3. Power-tool task commands](#3-power-tool-task-commands)
- [4. Screw commands (without the robot)](#4-screw-commands-without-the-robot)
- [5. Other commands](#5-other-commands)
- [6. Watching what happens](#6-watching-what-happens)
- [7. Stopping](#7-stopping)

All commands assume ROS 2 Humble is sourced (`source /opt/ros/humble/setup.bash`, usually in `~/.bashrc`). The
script commands are run from the package folder:

```bash
cd ~/ws_livox/src/g1_gazebo_teleop
```

---

## 1. One-time setup

### Rate-limit the robot's joint states

In `scripts/make_robot.py`, add one line right after
`ET.SubElement(p, "topic").text = f"/{model_name}/joint_states"`:

```python
    ET.SubElement(p, "update_rate").text = "200"
```

- **Why:** without it, Gazebo publishes all 43 joints every 1 ms physics step, about 870 messages/s. Over CycloneDDS
  (UDP) that overflows the receive buffers and the robot's commands and data get dropped; a free-standing robot then
  falls. 200 Hz is four times what the walking policy needs.

### Optional: bigger network receive buffers

```bash
sudo sysctl -w net.core.rmem_max=8388608 net.core.rmem_default=8388608
```

- **Why:** this further reduces dropped ROS messages under CycloneDDS. It lasts until you reboot. To make it
  permanent:
  `echo -e "net.core.rmem_max=8388608\nnet.core.rmem_default=8388608" | sudo tee /etc/sysctl.d/60-ros-dds.conf`.

---

## 2. Start the simulation

### Default: the robot mounted at the table

```bash
ros2 daemon stop
ros2 launch ~/ws_livox/src/g1_gazebo_teleop/launch/g1_gazebo.launch.py
```

- **What it does:**
  - Builds the screw plugin if needed and starts Gazebo with `worlds/warehouse_floor.sdf`.
  - Spawns the G1 **mounted in place** at (2.30, 2.00), facing table c1, with the screw-and-nut mechanism and the
    power tool on the table.
  - Starts the ROS↔Gazebo bridge, `g1_walker.py` (holds the stance), `screw_controller.py` and
    `power_tool_task.py`.
- **Ready when** the terminal prints `power tool task ready` and `fixed base: holding the stance`.
- **Why `ros2 daemon stop`:** it clears ROS discovery left over from an earlier run.

### Launch arguments

Add any of these to the launch command, e.g. `... g1_gazebo.launch.py gui:=false`.

| Argument | Default | Details |
|---|---|---|
| `fixed_base:=true\|false` | `true` | `true`: the pelvis is fixed to the world; the robot can't walk or fall and only uses its arm. `false`: free-standing robot balanced by the walking policy; it can walk, and START TASK walks or steps up to the table. Less reliable: the policy can fall near the table. |
| `spawn_x:=<m> spawn_y:=<m>` | `2.05`, `2.00` | Where the robot appears, facing +x. With `fixed_base:=true` and the defaults, the robot is placed at the working spot (2.30, 2.00). |
| `gui:=true\|false` | `true` | `false` runs Gazebo without its window (headless). |
| `walker:=true\|false` | `true` | Start `g1_walker.py`. Without it nothing holds the joints. |
| `screw:=true\|false` | `true` | Start `screw_controller.py`, which section 4 needs. |
| `task:=true\|false` | `true` | Start `power_tool_task.py`, which section 3 needs. |
| `world:=<file>` | `worlds/warehouse_floor.sdf` | Another world file. |

### Free-standing, walking robot from the bay centre

```bash
ros2 launch ~/ws_livox/src/g1_gazebo_teleop/launch/g1_gazebo.launch.py fixed_base:=false spawn_x:=0 spawn_y:=0
```

- **Use it for** walking with the keyboard (section 5) or START TASK including the walk to the table.

---

## 3. Power-tool task commands

All task commands go through `scripts/task_cmd.py`. It sends the command on `/task/command` and prints the task's
state. Each command runs as one job:
- The next command replaces the running job; STOP TOOL and ABORT act at once.
- Send the next step only once `STATUS` shows `... done`.
- If a step fails, the state shows `<COMMAND> FAILED: <reason>`.

Equivalent without the script:

```bash
ros2 topic pub --once /task/command std_msgs/msg/String "data: 'PICK UP POWER TOOL'"
```

### `START TASK`

```bash
python3 scripts/task_cmd.py START TASK
```

- **What it does:** runs the whole sequence: WALK TO TABLE → PICK UP POWER TOOL → ALIGN WITH SCREW → ENGAGE TOOL →
  SCREW IN 30 mm → SCREW OUT 30 mm → RELEASE TOOL.
- **When:** any time the robot isn't holding the tool. With the mounted robot the walk is skipped.
- **You see:** `PHASE 1 APPROACH`, then `PHASE 2 PICKUP`, … `PHASE 6 COMPLETION`, then `START TASK done`. About
  80 s with the mounted robot.
- **Same as:** `RUN FULL SEQUENCE`.

### `STATUS`

```bash
python3 scripts/task_cmd.py STATUS
```

- **What it does:** prints the latest state and sends nothing.
- **Example output:**
  ```
  job=PICK_UP_POWER_TOOL info="PHASE 2 PICKUP: around the handle" attached=0 contact=0 aligned=0 engaged=0
  screw_pos=+0.0000 lateral_mm=213.5 angle_deg=4.1 motor_rev_s=+0.00 tool_tilt_deg=0.2
  ```
- **What the fields mean:**
  - `attached`: the tool is held (grasp joint).
  - `contact`: the socket touches the screw head (physics contacts).
  - `aligned`: the socket is on the screw axis with the head inside it.
  - `engaged`: the socket has stayed seated on the head (the hexagons are locked together).
  - `screw_pos`: slide position in metres (0 = half in, + = further in).
  - `lateral_mm`: socket distance from the screw axis.
  - `angle_deg`: tool angle to the screw axis.

### `WALK TO TABLE`

```bash
python3 scripts/task_cmd.py WALK TO TABLE
```

- **What it does (phase 1, APPROACH):** plans a collision-free path around the tables and walls (A*) and walks it
  with the walking policy. Then it slows down, tucks the right arm, turns to face table c1 and steps up to the
  working spot (2.30, 2.00).
- **When:** only with `fixed_base:=false`. With the mounted robot it reports `already at the table` at once.
- **Shortcuts:** within 0.6 m of the spot it skips the path; within 0.2 m it doesn't step at all and works from
  where it stands.
- **Fails with:** `the robot fell` (the walker respawns the robot; send the command again), `no collision-free path
  to the table`, or `walking timed out`.

### `PICK UP POWER TOOL`

```bash
python3 scripts/task_cmd.py PICK UP POWER TOOL
```

- **What it does (phase 2, PICKUP):**
  1. Opens the right hand.
  2. Lifts the hand clear of the table edge if it's tucked low.
  3. Moves to the pre-grasp beside the handle, then around the handle.
  4. Closes the fingers and attaches the tool (grasp joint, only if the palm is really at the handle).
  5. Lifts the tool 8 cm.
- **When:** the robot is at the table and not holding the tool.
- **You see:** `open hand, pre-grasp` → `around the handle` → `close hand, grasp` → `lift`, then
  `attached=1`.
- **Same as:** `PICK UP`.
- **Fails with:** `the tool is out of reach: WALK TO TABLE first`, `arm did not reach the target (...)`, or
  `grasp not made (...)` or `the tool came loose`.

### `ALIGN WITH SCREW`

```bash
python3 scripts/task_cmd.py ALIGN WITH SCREW
```

- **What it does (phase 3, POSITIONING):** brings the tool 10 cm short of the screw head, then servoes the socket
  onto the screw axis (its bottom 3 cm, its rim 18 mm before the head), with the tool upright and coaxial. While the
  socket is off the axis it is held further back, so it cannot catch on the side of the head. If it is still
  swinging after 15 s, it starts the servo afresh once.
- **When:** holding the tool (`attached=1`).
- **You see:** `towards the screw` → `aligning the socket with the screw axis` →
  `aligned, socket 18 mm from the head, lateral 0.9 mm, angle 0.1 deg`.

### `ENGAGE TOOL`

```bash
python3 scripts/task_cmd.py ENGAGE TOOL
```

- **What it does (phase 4, CONTACT):** fits the hex socket onto the hex head.
  1. Lines the hexagons up: turns the chuck slowly until the plugin's `phase_deg` is within 3°.
  2. Pushes the socket along the axis at 5 mm/s until the head is seated in it (`engaged=1`).
  3. If the rim lands on the head face instead, jogs the motor back and forth while pressing lightly, so the socket
     drops on.
  4. Presses lightly for 1.5 s and checks it stays seated. Retries up to 3 times.
- **When:** after ALIGN WITH SCREW (it realigns by itself if needed).
- **You see:** `lining the socket up with the hex head` → `pushing the socket onto the head` →
  `socket on the head, 12.0 mm deep, lateral 1.7 mm, angle 0.3 deg: ready to drive`, with `engaged=1`.

### `SCREW IN [rev/s]`

```bash
python3 scripts/task_cmd.py SCREW IN          # at the current tool speed (default 1 rev/s)
python3 scripts/task_cmd.py SCREW IN 0.5      # at 0.5 rev/s (also becomes the tool speed)
```

- **What it does (phase 5, OPERATION):** runs the tool **clockwise**, which drives the screw **in** (10 mm per
  turn). It fits the socket first if needed. The hand follows the screw head as it moves, keeping the socket
  pressed on.
- **Torque:** physics only. The motor turns the socket (a DC motor's torque-speed line: 0.25 N m per rad/s short of the commanded
  speed, 1.6 N m stall at 1 rev/s; the screw needs about 0.12 N m, so it runs at about 0.93 rev/s) and the socket's walls turn
  the head; the plugin adds nothing. While driving, `phase_deg` sits at about ±17° (the socket's play taken up)
  and `screw_w` matches `chuck_w`.
- **Stops by itself** when:
  - the screw reaches +50 mm (the arm's reach), or the end of the screw's travel;
  - the socket starts to come off the head;
  - you send STOP TOOL.
- **You see:** `screwing IN, moved 10.9 mm, screw at +10.9 mm`, with `engaged=1` and `screw_pos` rising.

### `SCREW OUT [rev/s]`

```bash
python3 scripts/task_cmd.py SCREW OUT
python3 scripts/task_cmd.py SCREW OUT 1.5
```

- **What it does:** the same as SCREW IN, but **anticlockwise**: drives the screw **out**. It stops at −50 mm (the
  arm's reach) or the end of travel.
- **You see:** `screw_pos` falling.

### `SET TOOL SPEED <rev/s>`

```bash
python3 scripts/task_cmd.py SET TOOL SPEED 1.5
```

- **What it does:** sets the motor speed for the next SCREW IN/OUT. If the tool is already running, the speed
  changes at once.

### `STOP TOOL`

```bash
python3 scripts/task_cmd.py STOP TOOL
```

- **What it does:** motor off **immediately**. A running SCREW IN/OUT ends, and the arm holds where it is with the
  tool still in the hand.
- **Same as:** `STOP`.

### `RELEASE TOOL`

```bash
python3 scripts/task_cmd.py RELEASE TOOL
```

- **What it does (phase 6, COMPLETION):**
  1. Motor off; pulls the socket off the head, 8 cm back along the axis.
  2. Carries the tool back to where it was picked up and lowers it onto the table.
  3. Releases the grasp and opens the hand.
  4. Withdraws and tucks the arm.
- **You see:** `withdrawing the tool` → `putting the tool back` → `RELEASE TOOL done`, with `attached=0`.

### `ABORT`

```bash
python3 scripts/task_cmd.py ABORT
```

- **What it does:** stops everything at once: the job, the motor and walking. It hands the arm back to the walker,
  so the arm drops to its hold pose. The hand isn't opened, so a held tool stays held.

### Task node parameters

Set when starting the node by hand. The launch uses the defaults.

| Parameter | Default | Meaning |
|---|---|---|
| `tool_speed` | `1.0` | Motor speed in rev/s |
| `screw_travel` | `0.03` | Metres driven in, then out, by START TASK |
| `screw_reach_in` / `screw_reach_out` | `0.05` / `-0.05` | Screw positions where SCREW IN / OUT stop (arm reach) |
| `walk_speed` | `0.3` | Walking speed in m/s (`fixed_base:=false`) |

---

## 4. Screw commands (without the robot)

These drive the screw directly, as if turned by hand, through `scripts/screw_cmd.py` → `/screw/command` →
`screw_controller.py`. The thread always holds: the screw moves 10 mm per turn, at 10 mm/s (1 rev/s) by default,
with smooth acceleration. While the power tool is engaged on the screw, these commands are ignored.

Equivalent without the script:

```bash
ros2 topic pub --once /screw/command std_msgs/msg/String "data: 'MOVE IN'"
```

### `MOVE IN`

```bash
python3 scripts/screw_cmd.py MOVE IN
```

- **What it does:** turns the screw clockwise, so it moves **in**, until STOP or the end of travel (+0.12 m, head
  seated on the nut).
- **Same as:** `ROTATE CLOCKWISE`, `IN`, `CW`.

### `MOVE OUT`

```bash
python3 scripts/screw_cmd.py MOVE OUT
```

- **What it does:** turns the screw anticlockwise, so it moves **out**, until STOP or the end of travel (−0.10 m).
- **Same as:** `ROTATE ANTICLOCKWISE`, `OUT`, `CCW`.

### `ROTATE CLOCKWISE` / `ROTATE ANTICLOCKWISE`

```bash
python3 scripts/screw_cmd.py ROTATE CLOCKWISE
python3 scripts/screw_cmd.py ROTATE ANTICLOCKWISE
```

- **What it does:** identical to MOVE IN and MOVE OUT. A screw in a fixed nut can't turn without moving along its
  axis.

### `STOP`

```bash
python3 scripts/screw_cmd.py STOP
```

- **What it does:** slows the screw to a stop, then lets go; the thread friction holds it.

### `SET POSITION <m>`

```bash
python3 scripts/screw_cmd.py SET POSITION 0.05     # 5 cm further in than half-inserted
python3 scripts/screw_cmd.py SET POSITION 0        # back to half inserted
python3 scripts/screw_cmd.py SET POSITION -0.05    # 5 cm out
```

- **What it does:** drives the screw to a slide position and slows down to stop within 0.3 mm of it. Valid range
  −0.10 to +0.12 m; values outside it are clamped, with a warning.

### `STATUS`

```bash
python3 scripts/screw_cmd.py STATUS
```

- **What it does:** prints `/screw/state` and sends nothing.
- **Example output:** `mode=HOLD pos=+0.0500m angle=+31.42rad turns=+5.00 speed=+0.00rev/s`.

---

## 5. Other commands

### Drive the walking robot with the keyboard (`fixed_base:=false` only)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5
```

- **What it does:** publishes `/cmd_vel`, which the walking policy follows: forward/back up to 1.0/0.5 m/s,
  sideways 0.4 m/s, turning 1 rad/s.
- **Don't run it during a task job:** the task also publishes `/cmd_vel` while it runs.

### Open or close both hands

```bash
python3 scripts/g1_hand_controller.py                # terminal A: the helper node
ros2 topic pub --once /g1/hand_command std_msgs/msg/String "data: 'close'"   # terminal B: 'open' or 'close'
```

- **What it does:** opens or closes the fingers of both hands.
- **Don't run it during the task:** it publishes to the same finger topics.

### Run a node by itself, e.g. with other parameters

```bash
python3 scripts/power_tool_task.py --ros-args -p use_sim_time:=true -p tool_speed:=0.5
```

- **When:** start the simulation with `task:=false` first, so only one task node runs.

---

## 6. Watching what happens

| Command | Shows |
|---|---|
| `ros2 topic echo /task/state` | Task state, continuously (what `task_cmd.py STATUS` prints once) |
| `ros2 topic echo /power_tool/status` | Plugin status: attached, contact, aligned, engaged, motor command, chuck speed and motor torque, screw speed, lateral/angle/axial error, hex phase, screw slide and spin, blocked |
| `ros2 topic echo /power_tool/poses` | Palm, tool grasp, tool tip and screw head poses in the world |
| `ros2 topic echo /screw/state` | Screw controller status |
| `ros2 topic echo /g1/odom --field pose.pose.position` | Robot position |
| `ros2 topic hz /g1/joint_states` | Joint-state rate: about 200 Hz with the setup line, about 870 Hz without |
| `gz model -m g1 -p` | True pose of the robot in Gazebo (`power_tool` for the tool) |

---

## 7. Stopping

- **Simulation:** press `Ctrl+C` in the launch terminal. If anything is left behind: `pkill -f "gz sim"`.
- **Tool motor only:** `python3 scripts/task_cmd.py STOP TOOL`.
- **Everything the task is doing:** `python3 scripts/task_cmd.py ABORT`.
