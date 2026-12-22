# `scripts/power_tool_task.py`

Source: [scripts/power_tool_task.py](../../scripts/power_tool_task.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

The power-tool task at the bolted flange. It is a ROS 2 node running at `RATE = 20` Hz, and each command runs as a
Python **generator** (a "job"). Each `yield` is one tick, so a job can wait or loop without blocking the node.

**Which bolt is which comes from the camera only.** Every bolt has an ArUco marker beside it (id = the bolt's
number) at a fixed 45 mm radially out from the bolt's centre. The robot turns and leans its torso to look at the
flange (which stands sideways, its face to the robot's right), finds the markers in the D435 images, goes from each marker to its bolt by that offset and refines the centre on the bolt's head
([`flange_vision.py`](flange_vision.py.md)). `TIGHTEN 2` works on the bolt beside marker 2, wherever it is. The
plugin's true bolt poses (`truth_bolt_*`) are not used.

- **Commands on `/task/command`:**
  - `TIGHTEN <id> [<id> …]` / `TIGHTEN ALL`
  - `LOOSEN <id> [<id> …]` / `LOOSEN ALL`
  - `START TASK` (tighten every bolt the camera sees standing out)
  - `LOCATE BOLTS` (or `FIND MARKERS`)
  - `WALK TO TABLE`
  - `PICK UP POWER TOOL`
  - `SELECT BOLT <id>`
  - `ALIGN WITH BOLT` (or `ALIGN WITH SCREW`)
  - `ENGAGE TOOL`
  - `SCREW IN [rev/s]` (tighten the selected bolt)
  - `SCREW OUT [rev/s]` (loosen it `loosen_turns`)
  - `SET TOOL SPEED <rev/s>`
  - `STOP TOOL`
  - `RELEASE TOOL`
  - `ABORT`
- **In:** `/g1/joint_states`, `/g1/odom`, `/power_tool/poses`, `/power_tool/status`, `/d435/image`,
  `/d435/depth_image`, `/d435/camera_info`.
- **Out:**
  - `/task/state`
  - `/g1/arm_targets` (with the waist and left-arm joints while the torso is turned, to look or to work)
  - `/g1/<finger>/cmd`
  - `/cmd_vel`
  - `/power_tool/motor`
  - `/power_tool/grasp`
- **Parameters:**
  - `walk_speed` (0.3 m/s)
  - `tool_speed` (1 rev/s)
  - `loosen_turns` (3 turns = 7.5 mm: LOOSEN, SCREW OUT)
  - `look_yaw`, `look_roll`, `look_pitch` (1.0, 0.45, −0.4 rad), `work_yaw` (0.6 rad): the torso postures above
  - `bolt_pitch` (0.0025 m/turn: must match the plugin's `pitch`)
  - `gazebo_camera` (true: correct Gazebo's half-pixel principal point; false for a real camera)

**Constants:**
- **Scene and planning:**
  - `OBSTACLES`: the 3 tables.
  - `BAY`: the wall limit.
  - `STAND = (2.30, 2.00, 0)`: the working spot.
  - `STAGING` and `PRE_STAGING`: approach points.
  - `ROBOT_RADIUS` and `GRID`: for the planner.
- **Hand:** `FINGERS_OPEN` and `FINGERS_CLOSED`.
- **Grasp offset:** `PALM_TO_GRASP`, the handle centre in the palm frame (the same as the plugin's).
- **Socket depth:** `SOCKET_DEPTH` = 0.012 m, how far the hex head goes into the socket past its bottom (the tool tip).
- **Torso postures** (waist yaw + = turned left, roll + = leaning right, pitch − = leaned back); each is a parameter:
  - **Looking:** `LOOK_YAW, LOOK_ROLL, LOOK_PITCH` = 1.0, 0.45, −0.4 rad. Straight ahead the flange is ~60° to the left,
    out of the D435's view. Only turned, the camera sees the face 45–65° off its normal and the markers nearest the
    table were not detected (partly behind the bolt heads); leaning right as well moves the camera ~20 cm towards
    the face's normal, every marker within 37°, all six found.
  - **Working:** `WORK_YAW` = 0.6 rad, upright, while the tool is on the bolts (pointing left, +y). The right shoulder
    comes forward; at 0.3 the wrist yaw was within 10° of its limit on the bolts nearest the table and the wrist,
    sagging under the tool, ran into it. At 0.6 every arm joint stays 15° or more inside its range on every bolt.
  - **Left arm:** `LEFT_TUCK` (the right arm's tuck, mirrored) is sent with the waist: held forward, the left hand
    swings in front of the camera when the torso turns left.
- **Loose:** `LOOSE_PROTRUSION` = 2 mm: a head standing out more than this is loose (START TASK tightens it).
- **Fully out:** `FULLY_OUT_PROTRUSION` = 18.5 mm: a head out this far is at the end of its 20 mm thread (LOOSEN skips it).
- **Arm postures:**
  - `ARM_REST`: the IK seed and null-space posture.
  - `ARM_TUCK`: hand low at the side, used for approaching the table.

**Module level**

| Function / class | What it does |
|---|---|
| `Abort` | Exception: the job fails, with a message. |
| `Fell(Abort)` | The robot fell. The task also opens the hand and hands the arm back to the walker, so a respawned robot starts with a free arm. |
| `blocked(x, y, r)` | Is the point within `r` of a wall or table? Tables are treated as rotated boxes. |
| `plan_path(start, goal)` | A* on a 5 cm grid around the inflated obstacles, then shortcuts the path by line of sight. Returns a list of waypoints, or aborts. |
| `main()` | Spins the node. |

**`PowerToolTask`: inputs and plumbing**

| Method | What it does |
|---|---|
| `__init__()` | Parameters, state, the right arm's kinematics (`RightArm`), publishers, subscriptions, and two timers: the 20 Hz `tick` and the status `report`. |
| `on_joints(m)` | Stores the joint positions (name → value). |
| `on_odom(m)` | Stores the pelvis pose in the world, `self.base = (p, R)`. |
| `on_poses(m)` | Parses `/power_tool/poses` into `self.poses[name] = (p, R)`. |
| `on_camera_info(m)` | Stores the camera matrix (with Gazebo's half-pixel correction when `gazebo_camera`). The colour and depth images are stored as they arrive. |
| `on_status(m)` | Parses `/power_tool/status` into the dict `self.tool`. |
| `busy(text)` / `accept(text)` | One job at a time: `busy` refuses a job command while a job runs (sets `reply` to `REFUSED ...: busy with <job> (<phase>)` and logs it); `accept` sets `reply` to `ACCEPTED ...`. |
| `on_command(m)` | Job commands (TIGHTEN, LOOSEN, SCREW IN/OUT and the rest below) go through `busy` first; STOP TOOL, ABORT, SET TOOL SPEED and SELECT BOLT are always taken. **TIGHTEN / LOOSEN:** parses the ids (or ALL) and starts `bolt_job`. **SELECT BOLT:** sets the target. Otherwise parses a command and an optional trailing number. **STOP TOOL:** motor off, and ends a SCREW job. **ABORT:** stops everything and releases the arm. **SET TOOL SPEED:** changes the speed, including on the fly. **SCREW IN/OUT:** starts the `screw` job. **Others:** start their job (`full_sequence`, `locate_bolts`, `walk_to_table`, `pick_up`, `align`, `engage`, `release`). |
| `start(gen, name)` | Replaces the running job; the motor is turned off unless the new job is a SCREW job; a job stopped while the torso is turned hands the waist back, unless the tool is in the hand (it may be on a bolt: RELEASE TOOL straightens the torso after backing off). |
| `tick()` | Advances the current job one step. **When it finishes:** `"<job> done"`, with the job's `TASK COMPLETE` summary appended. **Each new phase** (the info text up to its first comma) is logged as `[<job>] <info>`. **On `Abort`:** motor off, stop walking, waist handed back, `"<job> FAILED: ..."`; on `Fell`, also release the arm. **Also:** keeps station at the table while a job runs, and sends the arm command. |
| `report()` | Publishes `/task/state`: job, info, `reply` (the answer to the last command), the target bolt, the bolt the socket is on, the bolts seen, and the main plugin values (attached, contact, aligned, engaged, lateral, angle, motor, tool tilt). |

**Outputs: motor, hand, base, arm**

| Method | What it does |
|---|---|
| `set_motor(w)` | Tool motor speed in rad/s, sent to the plugin. |
| `fingers(target)` | Sends finger angles. |
| `stop_walking()` | Zero `/cmd_vel` and resets the speed ramp. |
| `drive(vx, vy, wz)` | Sends `/cmd_vel` with acceleration limits (`vel_acc`); the walking policy stumbles on sudden steps in its command. |
| `send_arm()` | Publishes the arm's joint command `q_cmd` on `/g1/arm_targets`, plus, while the torso is turned (`waist_cmd`), the waist and the left arm's `LEFT_TUCK`. |
| `step_tuck()` | One tick of moving the arm to `ARM_TUCK` in joint space, rate-limited. Returns True once there. |
| `tuck_arm()` | Job helper: `step_tuck` until done or timed out. |
| `release_arm()` | Stops commanding the arm (and waist) and sends an empty message, so the walker holds them again. |
| `hold_here()` | Sets the station to where the robot stands now, facing the table, and turns station-keeping on. |
| `at_stand(tol, yaw_tol)` | Is the robot within 0.2 m and 0.2 rad of `STAND`? |
| `keep_station()` | While the robot works at the table: if it has drifted more than 5 cm or 5°, walk it back gently; otherwise command zero velocity. |

**Job helpers (generators)**

| Method | What it does |
|---|---|
| `wait(s)` | Yields for `s` seconds. |
| `check_upright()` | Raises `Fell` if the pelvis is below 0.5 m or tilted more than 0.6 rad. Raises `Abort` if there is no odometry. |
| `wait_for_data()` | Waits up to 30 s for odometry, the arm joints, the tool pose and the plugin status. Aborts and names whatever is missing. |
| `pelvis()` | Pelvis pose as a 4×4 matrix. |
| `arm_q()`, `waist_q()` | Measured right-arm (7) and waist (3) joint angles. |
| `palm_measured()` | Palm pose from the plugin. |

**Arm control**

| Method | What it does |
|---|---|
| `command_palm(p, R)` | One control step toward a palm pose in the world. It converts the pose to the pelvis frame and applies a slowly learned model-offset correction (measured palm vs. the kinematics of the measured joints). It solves IK, seeded from the last command, limits joint speed to 0.8 rad/s, and stores the IK residual in `last_ik`. |
| `move_palm(p, R, speed, tol, rot_tol, timeout, settle)` | Moves the palm along a straight line in the world, then waits until the measured palm is within tolerance. On failure it reports the position and rotation error, IK residual, worst joint lag and the model offset. |
| `palm_for_tip(p_tip, R_tip)` | Palm pose that puts the tool tip at the given pose, using the measured palm→tip transform of the held tool. |
| `screw_frame()` | The target bolt as the camera saw it: head face centre (moved along the axis by `face_shift`, what the tool has turned it since), and the axis. Aborts if the bolt has not been located. |
| `tip_target(standoff)` | Tip target on the bolt's axis, `standoff` before the head face (negative presses in). The socket is coaxial and the tool upright, handle down. |
| `servo_step(standoff)` | One tick of closed-loop control on the measured tool tip. P control on the tip error, with bounded integrators (0.04 per tick): lateral, rotation, and axial only before contact. |
| `servo_tip(standoff, tip_tol, rot_tol, axial_tol, timeout, settle)` | Servoes the tip until it is on the axis at the standoff, within tolerances. |
| `_servo_once(standoff)` | One servo tick with no completion check; used while screwing. |

**Jobs: the phases**

| Method | What it does |
|---|---|
| `camera_pose()` | The D435 optical frame in the world: pelvis odometry × the URDF chain with the measured waist joints. |
| `locate_bolts(frames, timeout)` | **Phase 0, looking.** Turns and leans the torso (`look_yaw/roll/pitch`), measures 8 frames with `flange_vision`, straightens up. Keeps every marker seen in at least half the frames (and 2) as `self.bolts[id]`; reports each bolt's position and whether it is tight or how far its head stands out. |
| `walk_to_table()` | **Phase 1, approach.** Already at `STAND`: hold here. Within 0.6 m: final approach only. Otherwise: plan to `PRE_STAGING`/`STAGING` and follow the path with pure pursuit (rate-limited commands). Final approach: slow down, tuck the arm, turn to face the table, then step up unless already close (steps next to the table are where the policy falls). Ends by holding the spot. |
| `pick_up()` | **Phase 2, pickup.** Checks the tool is within reach and holds the spot. Opens the hand. If the hand is tucked below the tabletop, lifts it straight up first, then pulls it back if it starts level with the tool. Then pre-grasp, around the handle, close the fingers, grasp (sent every tick until the plugin attaches), lift. |
| `lean(pitch, yaw, roll)` | Only with the pelvis mounted (`fixed_base`): walking, the walker ignores waist targets. Moves the waist to (yaw, roll, pitch) at 0.3 rad/s, the arm joints held (a held tool moves with the torso); True once there (within 0.05 rad). The waist stays commanded until `waist_cmd` is None. Clears `palm_goal`, so the next straight-line move starts from where the palm now is. |
| `work_posture()` / `straighten()` | Torso to `work_yaw` (upright) for the tool on the bolts / back to straight ahead, then handed back to the walker. |
| `align()` | **Phase 3, positioning.** Turns the torso to `work_yaw` (`work_posture`), then moves the tool 7 cm short of the target bolt's head (not further back: the palm is 0.30 m behind the tip, and from 10 cm the hand had to come within 15 cm of the chest, where the arm cannot hold the tool level in front of the upper bolts), then servoes the socket onto the axis at 45 mm and then 30 mm (one retry with fresh integrators if it times out). Reports the lateral, angular and axial error. |
| `index_socket(standoff, tol_deg, timeout)` | Turns the chuck slowly (motor = −4·phase, at most 1.5 rad/s) until the socket's hexagon lines up with the head's (`phase_deg` within 3°), holding the tool on the axis. |
| `engage()` | **Phase 4, contact.** Lines the hexagons up (`index_socket`), pushes the socket along the axis at 5 mm/s until seated (`engaged`), jogs the motor ±0.8 rad/s if the rim lands on the head face, then presses lightly and checks it stays seated. Retries up to 3 times. Aborts if the socket went onto a different bolt than the target. |
| `chuck_angle()` | The chuck's angle from the plugin status (the tool's own encoder). |
| `screw(direction, turns)` | **Phase 5, operation.** Engages if needed, then runs the motor. **+1 (tighten):** until the bolt is tight: the head seats, the plugin holds the bolt, and the chuck stalls (below 15 % of the commanded speed for 0.5 s). **−1 (loosen):** `turns` turns, counted on the chuck. The hand follows the head along its axis (pitch × chuck turns, never further in than the camera saw the head stand out), holding the socket bottom 2 mm off the head face. The socket turns the head through contacts only. Aborts if the seating degrades (the arm cannot keep the socket on) or the socket is off the head for 1 s. Returns the result ("tight", "loosened 3.00 turns", …). |
| `withdraw(standoff)` | Backs the socket off the head along the bolt's axis (6 cm). |
| `bolt_job(action, ids)` | **TIGHTEN / LOOSEN.** Walks to the table if needed; always locates the bolts (a fresh look); aborts naming any id not found; skips bolts already done (TIGHTEN: head within `LOOSE_PROTRUSION`; LOOSEN: head out `FULLY_OUT_PROTRUSION` or more) and ends there if none is left; picks up the tool; for each id in order: align, engage, tighten or loosen, record how far the head moved, withdraw; then puts the tool back. |
| `release()` | **Phase 6, completion.** Pulls the socket off the head, 8 cm back along the axis, straightens the torso (`straighten`), and puts the tool back where it was picked up. Releasing the arm 15 mm short of the exact spot is fine if the tool already rests on the table. Then releases the grasp, opens the hand, withdraws and tucks the arm. |
| `full_sequence()` | START TASK: walk to the table, locate the bolts, then `bolt_job("TIGHTEN", …)` on every bolt whose head stands out more than `LOOSE_PROTRUSION`. |
