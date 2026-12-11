# `scripts/power_tool_task.py`

Source: [scripts/power_tool_task.py](../../scripts/power_tool_task.py) · Folder: [scripts/](README.md) · [Docs index](../README.md)

The power-tool task. It is a ROS 2 node running at `RATE = 20` Hz, and each command runs as a Python **generator**
(a "job"). Each `yield` is one tick, so a job can wait or loop without blocking the node.

- **Commands on `/task/command`:**
  - `START TASK`
  - `WALK TO TABLE`
  - `PICK UP POWER TOOL`
  - `ALIGN WITH SCREW`
  - `ENGAGE TOOL`
  - `SCREW IN [rev/s]`
  - `SCREW OUT [rev/s]`
  - `SET TOOL SPEED <rev/s>`
  - `STOP TOOL`
  - `RELEASE TOOL`
  - `ABORT`
- **Out:**
  - `/task/state`
  - `/g1/arm_targets`
  - `/g1/<finger>/cmd`
  - `/cmd_vel`
  - `/power_tool/motor`
  - `/power_tool/grasp`
- **Parameters:**
  - `walk_speed` (0.3 m/s)
  - `screw_travel` (0.03 m, used by START TASK)
  - `screw_reach_in` and `screw_reach_out` (±0.05 m: the slide range the arm can follow)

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
| `on_status(m)` | Parses `/power_tool/status` into the dict `self.tool`. |
| `on_command(m)` | Parses a command and an optional trailing number. **STOP TOOL:** motor off, and ends a SCREW job. **ABORT:** stops everything and releases the arm. **SET TOOL SPEED:** changes the speed, including on the fly. **SCREW IN/OUT:** starts the `screw` job. **Others:** start their job (`full_sequence`, `walk_to_table`, `pick_up`, `align`, `engage`, `release`). |
| `start(gen, name)` | Replaces the running job; the motor is turned off unless the new job is a SCREW job. |
| `tick()` | Advances the current job one step. **When it finishes:** `"<job> done"`. **On `Abort`:** motor off, stop walking, `"<job> FAILED: ..."`; on `Fell`, also release the arm. **Also:** keeps station at the table while a job runs, and sends the arm command. |
| `report()` | Publishes `/task/state`: job, info and the main plugin values (attached, contact, aligned, engaged, screw position, lateral, angle, motor, tool tilt). |

**Outputs: motor, hand, base, arm**

| Method | What it does |
|---|---|
| `set_motor(w)` | Tool motor speed in rad/s, sent to the plugin. |
| `fingers(target)` | Sends finger angles. |
| `stop_walking()` | Zero `/cmd_vel` and resets the speed ramp. |
| `drive(vx, vy, wz)` | Sends `/cmd_vel` with acceleration limits (`vel_acc`); the walking policy stumbles on sudden steps in its command. |
| `send_arm()` | Publishes the arm's joint command `q_cmd` on `/g1/arm_targets`. |
| `step_tuck()` | One tick of moving the arm to `ARM_TUCK` in joint space, rate-limited. Returns True once there. |
| `tuck_arm()` | Job helper: `step_tuck` until done or timed out. |
| `release_arm()` | Stops commanding the arm and sends an empty message, so the walker holds it again. |
| `hold_here()` | Sets the station to where the robot stands now, facing the table, and turns station-keeping on. |
| `at_stand(tol, yaw_tol)` | Is the robot within 0.2 m and 0.2 rad of `STAND`? |
| `keep_station()` | While the robot works at the table: if it has drifted more than 5 cm or 5°, walk it back gently; otherwise command zero velocity. |

**Job helpers (generators)**

| Method | What it does |
|---|---|
| `wait(s)` | Yields for `s` seconds. |
| `check_upright()` | Raises `Fell` if the pelvis is below 0.5 m or tilted more than 0.6 rad. Raises `Abort` if there is no odometry. |
| `wait_for_data()` | Waits up to 30 s for odometry, the arm joints and the plugin poses. Aborts and names whatever is missing. |
| `pelvis()` | Pelvis pose as a 4×4 matrix. |
| `arm_q()`, `waist_q()` | Measured right-arm (7) and waist (3) joint angles. |
| `palm_measured()` | Palm pose from the plugin. |

**Arm control**

| Method | What it does |
|---|---|
| `command_palm(p, R)` | One control step toward a palm pose in the world. It converts the pose to the pelvis frame and applies a slowly learned model-offset correction (measured palm vs. the kinematics of the measured joints). It solves IK, seeded from the last command, limits joint speed to 0.8 rad/s, and stores the IK residual in `last_ik`. |
| `move_palm(p, R, speed, tol, rot_tol, timeout, settle)` | Moves the palm along a straight line in the world, then waits until the measured palm is within tolerance. On failure it reports the position and rotation error, IK residual, worst joint lag and the model offset. |
| `palm_for_tip(p_tip, R_tip)` | Palm pose that puts the tool tip at the given pose, using the measured palm→tip transform of the held tool. |
| `screw_frame()` | Screw head face centre, orientation and axis. |
| `tip_target(standoff)` | Tip target on the screw axis, `standoff` before the head face (negative presses in). The socket is coaxial and the tool upright, handle down. |
| `servo_step(standoff)` | One tick of closed-loop control on the measured tool tip. P control on the tip error, with integrators (0.02 per tick): lateral, rotation, and axial only before contact. While the socket is more than 4 mm off the axis, the standoff is raised smoothly (up to 45 mm) so the wide socket cannot catch on the side of the head. |
| `servo_tip(standoff, tip_tol, rot_tol, axial_tol, timeout, settle)` | Servoes the tip until it is on the axis at the standoff, within tolerances. |
| `_servo_once(standoff)` | One servo tick with no completion check; used while screwing. |

**Jobs: the phases**

| Method | What it does |
|---|---|
| `walk_to_table()` | **Phase 1, approach.** Already at `STAND`: hold here. Within 0.6 m: final approach only. Otherwise: plan to `PRE_STAGING`/`STAGING` and follow the path with pure pursuit (rate-limited commands). Final approach: slow down, tuck the arm, turn to face the table, then step up unless already close (steps next to the table are where the policy falls). Ends by holding the spot. |
| `pick_up()` | **Phase 2, pickup.** Checks the tool is within reach and holds the spot. Opens the hand. If the hand is tucked below the tabletop, lifts it straight up first, then pulls it back if it starts level with the tool. Then pre-grasp, around the handle, close the fingers, grasp (sent every tick until the plugin attaches), lift. |
| `align()` | **Phase 3, positioning.** Moves the tool 10 cm short of the head, then servoes the socket onto the screw axis at a 3 cm standoff (one retry with fresh integrators if it times out). Reports the lateral, angular and axial error. |
| `index_socket(standoff, tol_deg, timeout)` | Turns the chuck slowly (motor = −4·phase, at most 1.5 rad/s) until the socket's hexagon lines up with the head's (`phase_deg` within 3°), holding the tool on the axis. |
| `engage()` | **Phase 4, contact.** Lines the hexagons up (`index_socket`), pushes the socket along the axis at 5 mm/s until seated (`engaged`), jogs the motor ±0.8 rad/s if the rim lands on the head face, then presses lightly and checks it stays seated. Retries up to 3 times. |
| `screw(direction, travel)` | **Phase 5, operation.** Realigns and engages if needed, then runs the motor (+1 = in, −1 = out). The hand follows the head, pressing 2 mm. It stops at the travel distance, the arm's reach limits (`reach_in`/`reach_out`), the end of the screw's travel, or STOP TOOL. The socket turns the head through contacts only. It stops cleanly if the seating degrades and aborts if the socket is off the head for 1 s. |
| `release()` | **Phase 6, completion.** Pulls the socket off the head, 8 cm back along the axis, and puts the tool back where it was picked up. Releasing the arm 15 mm short of the exact spot is fine if the tool already rests on the table. Then releases the grasp, opens the hand, withdraws and tucks the arm. |
| `full_sequence()` | START TASK: walk → pick up → align → engage → screw in `screw_travel` → screw out → release. |
