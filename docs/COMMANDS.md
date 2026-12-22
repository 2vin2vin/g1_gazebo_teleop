# Commands

Every command, each in its own section: what it does, when to use it, what you'll see, and an example.

[Docs index](README.md)

- [1. One-time setup](#1-one-time-setup)
- [2. Start the simulation](#2-start-the-simulation)
- [3. Power-tool task commands](#3-power-tool-task-commands)
- [4. Bolt commands (without the robot)](#4-bolt-commands-without-the-robot)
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
  - Builds the plugin if needed and starts Gazebo with `worlds/warehouse_floor.sdf`.
  - Spawns the G1 **mounted in place** at (2.30, 2.00), facing table c1, with the bolted flange (six bolts, an
    ArUco marker beside each) and the power tool on the table.
  - Starts the ROS↔Gazebo bridges, `g1_walker.py` (holds the stance), `screw_controller.py` (manual bolt drive)
    and `power_tool_task.py`.
- **Ready when** the terminal prints `power tool task ready` and `fixed base: holding the stance`.
- **Why `ros2 daemon stop`:** it clears ROS discovery left over from an earlier run.

### Launch arguments

Add any of these to the launch command, e.g. `... g1_gazebo.launch.py gui:=false`.

| Argument | Default | Details |
|---|---|---|
| `fixed_base:=true\|false` | `true` | `true`: the pelvis is fixed to the world; the robot can't walk or fall and only uses its arm (and turns and leans at the waist to look at and work on the flange). `false`: free-standing robot balanced by the walking policy; it can walk, and the bolt commands walk or step up to the table first. Less reliable: the policy can fall near the table, and the policy owns the waist, so the torso cannot turn: the sideways flange is out of the camera's view and the bolts out of the arm's reach (the bolt commands then fail). |
| `spawn_x:=<m> spawn_y:=<m>` | `2.05`, `2.00` | Where the robot appears, facing +x. With `fixed_base:=true` and the defaults, the robot is placed at the working spot (2.30, 2.00). |
| `gui:=true\|false` | `true` | `false` runs Gazebo without its window (headless). |
| `walker:=true\|false` | `true` | Start `g1_walker.py`. Without it nothing holds the joints. |
| `screw:=true\|false` | `true` | Start `screw_controller.py` (manual bolt drive), which section 4 needs. |
| `task:=true\|false` | `true` | Start `power_tool_task.py`, which section 3 needs. |
| `world:=<file>` | `worlds/warehouse_floor.sdf` | Another world file. |

### Free-standing, walking robot from the bay centre

```bash
ros2 launch ~/ws_livox/src/g1_gazebo_teleop/launch/g1_gazebo.launch.py fixed_base:=false spawn_x:=0 spawn_y:=0
```

- **Use it for** walking with the keyboard (section 5) or a task including the walk to the table.

---

## 3. Power-tool task commands

All task commands go through `scripts/task_cmd.py`. It sends the command on `/task/command` and prints the task's
state. Each command runs as one job, **one job at a time**:
- The script first prints the task's answer: `ACCEPTED TIGHTEN 2`, or `REFUSED TIGHTEN 2: busy with LOOSEN 3
  (PHASE 2 PICKUP: ...); wait for it or send ABORT`. A command that would start a job while another is running is
  refused, never queued; the running job carries on. Wait for it, or send `ABORT` first.
- Always accepted, even while a job runs: `STATUS`, `ABORT`, `STOP TOOL`, `SET TOOL SPEED`, `SELECT BOLT`.
- Every phase of the running job is printed in the launch terminal, e.g.
  `[TIGHTEN 2] PHASE 3 POSITIONING: towards bolt 2`. A job ends with `<COMMAND> done` (with a summary such as
  `bolt 3 already tight, skipped`) or `<COMMAND> FAILED: <reason>`.
- A whole `TIGHTEN`/`LOOSEN` of one bolt takes about 2 minutes of simulated time. With the Gazebo window open, or
  with other simulations running, the sim runs slower than real time and this can take several minutes of wall
  time: watch the launch terminal rather than sending the command again.

Equivalent without the script:

```bash
ros2 topic pub --once /task/command std_msgs/msg/String "data: 'TIGHTEN 2'"
```

**How the robot knows which bolt is which:** only from the camera. Each of the six bolts has an ArUco marker
(`DICT_4X4_50`) beside it whose number is the bolt's number, 45 mm radially out from the bolt's centre, its top edge
pointing away from the flange centre. The flange stands sideways at the front left of the robot, its face looking to
the robot's right. The robot turns its torso left and leans it, finds the markers in the D435 image (`/d435/image`), gets
each marker's pose from the depth image, goes from the marker to its bolt by that fixed 45 mm, and refines the centre
on the bolt's hex head. Bolt 0 is at 1 o'clock (seen facing the flange face), then clockwise: 1 at 3 (nearest the table), 2 at 5, 3 at 7, 4 at
9, 5 at 11. At start, bolts 0, 2 and 4 are 8 mm loose and 1, 3 and 5 are tight.

### `TIGHTEN <id> [<id> ...]`

```bash
python3 scripts/task_cmd.py TIGHTEN 2         # the bolt beside marker 2
python3 scripts/task_cmd.py TIGHTEN 0 2 4     # several, in this order
python3 scripts/task_cmd.py TIGHTEN ALL       # every bolt whose marker is found
```

- **What it does:**
  1. LOCATE BOLTS (always: a fresh look, since bolts may have been turned since the last one). A bolt the camera
     sees already seated is skipped (`bolt 3 already tight, skipped`); if nothing is left to do, the job ends here
     without touching the tool.
  2. PICK UP POWER TOOL, unless the tool is already in the hand.
  3. For each bolt: ALIGN WITH BOLT → ENGAGE TOOL → drive it clockwise until it is **tight** (the head seats on the
     flange and the motor stalls) → back the socket off 6 cm.
  4. RELEASE TOOL (puts the tool back).
- **You see:** `PHASE 0 LOOKING` … `PHASE 3 POSITIONING: towards bolt 2` … `PHASE 5 OPERATION: tightening bolt 2,
  1.85 turns, head moved +4.6 mm` … `TASK COMPLETE: bolt 2 tight`.
- **Fails with:** `no marker with id 7 found (seen: 0, 1, 2, 3, 4, 5)`, or any of the step failures below.
- **Also:** `TIGHTEN BOLT 2`.

### `LOOSEN <id> [<id> ...]`

```bash
python3 scripts/task_cmd.py LOOSEN 3
python3 scripts/task_cmd.py LOOSEN 1 3 5
```

- **What it does:** the same as TIGHTEN, but drives the bolt **anticlockwise** for `loosen_turns` turns (default
  3, which is 7.5 mm: the thread pitch is 2.5 mm), counted on the tool's chuck.
- **You see:** `loosening bolt 3, 1.50 turns, head moved -3.8 mm` … `TASK COMPLETE: bolt 3 loosened 3.00 turns`.

### `START TASK`

```bash
python3 scripts/task_cmd.py START TASK
```

- **What it does:** WALK TO TABLE (skipped with the mounted robot) → LOCATE BOLTS → TIGHTEN every bolt whose head
  the camera sees standing out more than 2 mm.
- **You see:** the LOCATE BOLTS report, then the TIGHTEN steps for the loose bolts, then `TASK COMPLETE: ...`, or
  `TASK COMPLETE: every bolt seen is tight`.
- **Same as:** `RUN FULL SEQUENCE`.

### `LOCATE BOLTS`

```bash
python3 scripts/task_cmd.py LOCATE BOLTS
```

- **What it does (phase 0, LOOKING):** turns the torso 1.0 rad left, leans it 0.45 rad right and 0.4 rad back, and
  tucks the left arm down (straight ahead the flange is out of the D435's view; leaning right puts the camera more
  in front of the flange face, so every marker is seen well), takes 8 frames, finds the markers, and straightens
  up. For every marker: its centre, the bolt by the 45 mm rule, the bolt refined on its head, and whether the head
  is seated (tight) or how far it stands out.
- **You see:** `PHASE 0 LOOKING: bolt 0 at (2.579, 2.247, 1.122) loose, head 8.0 mm out; bolt 1 at ... tight; ...`.
  The node's log has the details per marker.
- **Same as:** `FIND MARKERS`.
- **Needs** the mounted robot (`fixed_base:=true`) to turn and lean the torso; walking, the policy owns the waist
  and the flange is out of the camera's view (and the bolts out of the arm's reach).

### `STATUS`

```bash
python3 scripts/task_cmd.py STATUS
```

- **What it does:** prints the latest state and sends nothing.
- **Example output:**
  ```
  job=TIGHTEN_2 info="PHASE 5 OPERATION: tightening bolt 2, 1.85 turns, head moved +4.6 mm" attached=1 contact=1
  aligned=1 engaged=1 target=2 on_bolt=2 bolts_seen=0,1,2,3,4,5 lateral_mm=0.0 angle_deg=0.1 motor_rev_s=+1.00
  tool_tilt_deg=0.4
  ```
- **What the fields mean:**
  - `attached`: the tool is held (grasp joint).
  - `contact`: the socket touches the bolt head (physics contacts).
  - `aligned`: the socket is on the bolt's axis with the head inside it.
  - `engaged`: the socket has stayed seated on the head (the hexagons are locked together).
  - `target`: the bolt being worked on; `on_bolt`: the bolt the socket is on, or nearest to.
  - `bolts_seen`: the markers found so far.
  - `lateral_mm`: socket distance from the bolt's axis.
  - `angle_deg`: tool angle to the bolt's axis.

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

### `SELECT BOLT <id>`

```bash
python3 scripts/task_cmd.py SELECT BOLT 2
```

- **What it does:** picks the bolt that ALIGN WITH BOLT, ENGAGE TOOL and SCREW IN/OUT work on, for running the
  steps one by one. TIGHTEN and LOOSEN set it themselves. The bolt must have been located (LOCATE BOLTS).

### `ALIGN WITH BOLT`

```bash
python3 scripts/task_cmd.py ALIGN WITH BOLT
```

- **What it does (phase 3, POSITIONING):** turns the torso 0.6 rad left (`work_yaw`; the tool points left at the
  sideways flange, and turned the right arm reaches every bolt with room to spare), brings the tool 7 cm short of the selected bolt's head (where the camera
  saw it), then servoes the socket onto the bolt's axis, first 45 mm back, then 30 mm (its rim 18 mm before the
  head), with the tool upright and coaxial. If it is still swinging after 15 s, it starts the servo afresh once.
- **When:** holding the tool (`attached=1`) and a bolt selected.
- **You see:** `turning the torso to +0.60 rad` → `towards bolt 2` → `aligning the socket with bolt 2's axis` →
  `aligned, socket 18 mm from the head, lateral 0.3 mm, angle 0.1 deg`.
- **Same as:** `ALIGN WITH SCREW`.

### `ENGAGE TOOL`

```bash
python3 scripts/task_cmd.py ENGAGE TOOL
```

- **What it does (phase 4, CONTACT):** fits the hex socket onto the hex head.
  1. Lines the hexagons up: turns the chuck slowly until the plugin's `phase_deg` is within 3°.
  2. Pushes the socket along the axis at 5 mm/s until the head is seated in it (`engaged=1`).
  3. If the rim lands on the head face instead, jogs the motor back and forth while pressing lightly, so the socket
     drops on.
  4. Presses lightly for 1.5 s and checks it stays seated, on the selected bolt. Retries up to 3 times.
- **When:** after ALIGN WITH BOLT (it realigns by itself if needed).
- **You see:** `lining the socket up with the hex head` → `pushing the socket onto the head` →
  `socket on bolt 2's head, 12.0 mm deep, lateral 0.2 mm, angle 0.1 deg: ready to drive`, with `engaged=1`.

### `SCREW IN [rev/s]`

```bash
python3 scripts/task_cmd.py SCREW IN          # at the current tool speed (default 1 rev/s)
python3 scripts/task_cmd.py SCREW IN 0.5      # at 0.5 rev/s (also becomes the tool speed)
```

- **What it does (phase 5, OPERATION):** runs the tool **clockwise**, which tightens the selected bolt (2.5 mm per
  turn), until it is tight. It fits the socket first if needed. The hand follows the head along its axis (the
  chuck's turns × the pitch), keeping the socket on.
- **Torque:** physics only. The motor turns the socket (a DC motor's torque-speed line: 0.25 N m per rad/s short of
  the commanded speed, 1.6 N m stall at 1 rev/s; a free-running bolt needs about 0.12 N m, so it turns at about
  0.93 rev/s) and the socket's walls turn the head; the plugin adds nothing. While driving, `phase_deg` sits at
  about ±17° (the socket's play taken up) and `screw_w` matches `chuck_w`.
- **Tight:** when the head seats on the flange the bolt can't turn further; the chuck stops at full torque, and the
  task stops the motor once the chuck has stood still for 0.5 s.
- **Stops by itself** when the bolt is tight, the socket starts to come off the head, or you send STOP TOOL.
- **You see:** `tightening bolt 2, 1.85 turns, head moved +4.6 mm`, then `bolt 2 tight`.

### `SCREW OUT [rev/s]`

```bash
python3 scripts/task_cmd.py SCREW OUT
python3 scripts/task_cmd.py SCREW OUT 1.5
```

- **What it does:** the same as SCREW IN, but **anticlockwise**: loosens the bolt by `loosen_turns` turns (or until
  the end of its travel, 20 mm out).
- **You see:** `loosening bolt 2, ... head moved -3.8 mm`.

### `SET TOOL SPEED <rev/s>`

```bash
python3 scripts/task_cmd.py SET TOOL SPEED 1.5
```

- **What it does:** sets the motor speed for the next tightening / loosening. If the tool is already running, the speed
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
  1. Motor off; pulls the socket off the head, 8 cm back along the bolt's axis; turns the torso straight again.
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
| `loosen_turns` | `3.0` | Turns LOOSEN and SCREW OUT back a bolt out (2.5 mm each) |
| `look_yaw`, `look_roll`, `look_pitch` | `1.0`, `0.45`, `-0.4` | Torso posture to look at the flange (rad; yaw + = left, roll + = leaning right, pitch − = back) |
| `work_yaw` | `0.6` | Torso turned left this much (rad) while the tool is on the bolts |
| `bolt_pitch` | `0.0025` | Thread pitch in m per turn (must match the plugin's `pitch` in the world file) |
| `gazebo_camera` | `true` | Correct Gazebo's half-pixel principal point in `camera_info` (`false` for a real camera) |
| `walk_speed` | `0.3` | Walking speed in m/s (`fixed_base:=false`) |

---

## 4. Bolt commands (without the robot)

These turn one bolt directly, as if by hand, through `scripts/screw_cmd.py` → `/screw/command` →
`screw_controller.py`. Select the bolt first (`BOLT <id>`, the number of the marker beside it; bolt 0 at start).
The thread always holds: a bolt moves 2.5 mm per turn, at 2.5 mm/s (1 rev/s) by default, with smooth acceleration.
While the power tool is engaged on that bolt, these commands are ignored.

Equivalent without the script:

```bash
ros2 topic pub --once /screw/command std_msgs/msg/String "data: 'BOLT 2 MOVE IN'"
```

### `BOLT <id>`

```bash
python3 scripts/screw_cmd.py BOLT 2
python3 scripts/screw_cmd.py BOLT 4 MOVE OUT       # select and command at once
```

- **What it does:** selects the bolt the commands below turn (letting go of the previous one).

### `MOVE IN`

```bash
python3 scripts/screw_cmd.py MOVE IN
```

- **What it does:** turns the selected bolt clockwise, so it tightens, until STOP or it is tight (0 m, head seated
  on the flange).
- **Same as:** `ROTATE CLOCKWISE`, `IN`, `CW`.

### `MOVE OUT`

```bash
python3 scripts/screw_cmd.py MOVE OUT
```

- **What it does:** turns it anticlockwise, so it loosens, until STOP or the end of travel (−0.020 m, head 20 mm out).
- **Same as:** `ROTATE ANTICLOCKWISE`, `OUT`, `CCW`.

### `ROTATE CLOCKWISE` / `ROTATE ANTICLOCKWISE`

```bash
python3 scripts/screw_cmd.py ROTATE CLOCKWISE
python3 scripts/screw_cmd.py ROTATE ANTICLOCKWISE
```

- **What it does:** identical to MOVE IN and MOVE OUT. A bolt in a fixed nut can't turn without moving along its
  axis.

### `STOP`

```bash
python3 scripts/screw_cmd.py STOP
```

- **What it does:** slows the bolt to a stop, then lets go; the thread friction holds it.

### `SET POSITION <m>`

```bash
python3 scripts/screw_cmd.py SET POSITION -0.008   # head 8 mm out (loose)
python3 scripts/screw_cmd.py SET POSITION 0        # tight
python3 scripts/screw_cmd.py BOLT 3 SET POSITION -0.005
```

- **What it does:** drives the selected bolt to a slide position and slows down to stop within 0.2 mm of it. Valid
  range −0.020 to 0 m; values outside it are clamped, with a warning.

### `STATUS`

```bash
python3 scripts/screw_cmd.py STATUS
```

- **What it does:** prints `/screw/state` and sends nothing.
- **Example output:** `bolt=2 mode=HOLD pos=-0.0080m angle=-20.11rad turns=-3.20 speed=+0.00rev/s`.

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
| `ros2 topic echo /power_tool/status` | Plugin status: attached, contact, aligned, engaged, the bolt the socket is on, motor command, chuck speed, angle and motor torque, bolt speed, lateral/angle/axial error, hex phase, that bolt's slide and spin, blocked, and every bolt's slide (`slides`) |
| `ros2 topic echo /power_tool/poses` | Palm, tool grasp and tool tip poses in the world, and the true bolt head poses (`truth_bolt_<id>`, for checking; the task doesn't use them) |
| `ros2 topic echo /screw/state` | Manual bolt drive status |
| `ros2 run rqt_image_view rqt_image_view /d435/image` | What the robot's camera sees (the markers, during LOCATE BOLTS) |
| `ros2 run rqt_image_view rqt_image_view /wrist_cam/image` | What the right-wrist camera sees (the flange from the hand, while aligning and driving) |
| `ros2 topic echo /g1/odom --field pose.pose.position` | Robot position |
| `ros2 topic hz /g1/joint_states` | Joint-state rate: about 200 Hz with the setup line, about 870 Hz without |
| `gz model -m g1 -p` | True pose of the robot in Gazebo (`power_tool` for the tool) |

---

## 7. Stopping

- **Simulation:** press `Ctrl+C` in the launch terminal. If anything is left behind: `pkill -f "gz sim"`.
- **Tool motor only:** `python3 scripts/task_cmd.py STOP TOOL`.
- **Everything the task is doing:** `python3 scripts/task_cmd.py ABORT`.
