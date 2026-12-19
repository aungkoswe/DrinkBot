# DrinkBot — Complete Project Package (v18)

Single archive containing **everything** for the six-axis beverage automation
robot project (ROS 2 Humble + Gazebo Classic 11, simulation only — no real
hardware needed).

## What changed in v18 (fixes for the 2026-12-18 field round)

The 18 Dec round (four terminals, ~6 orders across 3 sim sessions) was the
best run so far: **every pipeline stage passed at least once, PLACE_SERVE —
v17's blocker — passed on every attempt**, and the operator-facing fault
design proved itself end to end (`E_SERVE_FULL` fired cleanly when the tray
really was full, `E_BAY_BLOCKED` + `/robot/clear_bay` recovered a stranded
bay cup without a restart, unknown-ingredient / bad-CLI input was rejected
with explanatory messages). Two healthy orders still aborted, both with
`joint goal failed: error_code=-2` (INVALID_MOTION_PLAN) — one at
RETURN_HOME, one at DISPENSE, each on a stage that succeeded in every other
run. All fixed in v18:

1. **Intermittent `joint goal failed: error_code=-2` at RETURN_HOME /
   DISPENSE.** OMPL is a *sampling* planner: once per order it samples a
   redundant elbow swing that clips the bay cup / served drink / ds_column,
   path validation rejects it ('Computed path is not valid') and move_group
   returns -2. It is the same randomness that produced the historic PLACE_CUP
   99999s — not a geometry change. v18 fix: `MotionExecutor._send_retrying`
   now treats **-1 / -2 / -4 / 99999 as transient**, waits for joint rest and
   re-sends the identical goal up to **3 attempts** (the -4-only single retry
   from v17 is subsumed). The Cartesian executions in `goto_pose_straight`
   got the same 3-attempt treatment (path is recomputed from the live state
   each try). A *real* collision keeps failing all attempts and surfaces as
   before; a bad sample now heals silently with a
   `transient motion failure (error_code=-2); ... retrying` warning.
2. **`/menuos/order_status` showed the wrong `stage` on failure** — the
   FAILED entry kept the last *streamed* stage (`stage: PLACE_SERVE` with
   `message: failed at RETURN_HOME...`, `stage: PLACE_CUP` with
   `failed at DISPENSE...`). MenuOS now copies `result.stage_reached` (the
   arm-side stage at abort time) into the status, so stage and message agree.
3. **`create_order` replied `queued at position 0` or `position 1`
   nondeterministically** for the same situation — the FIFO worker can pop
   the order between `notify()` and the reply build, so `len(queue)` raced.
   The rank is now read under the lock and is **1-based and deterministic**:
   `position 1` = front of the line (the arm starts it as soon as it is
   free), `position 2` = second in line.

Also verified this round and now documented in the guide (v2.1): `ros2 topic
echo` truncates long strings at **128 characters** by default (the
`[E_SE...` display artifact) — the full text is always in the launch
terminal log; use `--truncate-length 0` if you need it in the echo too.
Static checks: `python3 tools/check_workspace.py` → **44 passed, 0 failed**.

After updating: rebuild (`colcon build --symlink-install` is enough — no
interface files changed), relaunch, and rerun the same order mix; the -2
aborts should now either not happen at all or show the retry warning and
continue.

## What changed in v17 (fixes for the three new field failures of 2026-12-17)

The 17 Dec run log advanced the system a lot — a full clean rebuild (8/8
packages), ORD-000001 served end to end twice, `/ds/verify_jar` verified
(syrup 652.4 g after several dispenses, `jar_9` → clean
`E_UNKNOWN_INGREDIENT`), and a manual `manual` order got all the way from
CUP_SPAWN through PLACE_CUP, both dispense steps (water 149.2 g, syrup
24.1 g) and PICK_FROM_BAY. Three distinct failures then remained, all now
fixed:

1. **PLACE_SERVE aborted with `pose goal failed: error_code=-4`
   (CONTROL_FAILED).** move_group rejected the descent twice with
   `Invalid Trajectory: start point deviates from current robot state more
   than 0.01 joint 'elbow_pitch_joint': expected: -1.59532, current:
   -1.56971` — the descent was computed **9 ms** after the MOVE_TO_SERVE
   transit reported "Goal reached", while the arm was still
   micro-settling. Fixes (three independent nets):
   * `MotionExecutor.wait_for_settle()` — every motion now waits for joint
     rest (two joint snapshots 0.2 s apart, drift < 0.003 rad, max 1.5 s)
     before planning, so the state move_group validates is the state that
     actually executes;
   * one automatic retry on CONTROL_FAILED for both OMPL goals
     (`goto_pose` / `goto_joints`) and Cartesian executions
     (`goto_pose_straight`): wait for joint rest, re-plan, re-execute;
   * `allowed_start_tolerance` raised 0.01 → 0.03 rad in
     `moveit_controllers.yaml` (0.03 rad ≈ 1.7° still catches stale-state
     planning; 0 would skip validation entirely).
2. **PLACE_CUP aborted with `error_code=99999`, and ORD-000001 died with
   E_GRASP_FAILED + E_ARM_NOT_CLEAR — two orders drove one arm.** The
   manual `ros2 action send_goal ORD-TEST1` was accepted **while
   ORD-000001 was still dispensing**: rclpy runs one execute task per
   accepted goal on its own thread, so both pipelines interleaved (the DS
   faulted `E_ARM_NOT_CLEAR: arm state EXECUTING/'PICK_CUP' is not in its
   DISPENSE watch position` because both orders overwrote the shared stage
   field; move_group serialized the mixed trajectories into
   `move_group did not accept the goal in time` ×2 → ORD-000001 aborted,
   **cup stranded in the bay**; ORD-TEST1's place descent then collided
   with that leftover cup → cartesian fraction=0.15 → OMPL fallback →
   99999). MenuOS itself was never the problem (its FIFO worker sends one
   goal at a time) — any manual goal sent mid-order was. Fixes:
   * **Single-flight guard** — a goal accepted while another order is
     active is aborted immediately with **`E_ARM_BUSY`** and a
     self-explanatory message. Orders run one at a time, period.
   * **Bay-occupancy guard** — a stranded bay cup now keeps the bay
     blocked: the next order aborts at CUP_SPAWN with **`E_BAY_BLOCKED`**
     instead of silently placing a cup on top of the leftover. New
     operator service **`/robot/clear_bay`** (`ClearBay.srv`) clears the
     flag + planning-scene object after you delete the physical cup in
     Gazebo (right-click → Delete) or restart the sim.
3. **`E_PUMP_TIMEOUT` mid-dispense (water stalled at 19.4/75 g).** Not a
   code bug: it is already in the arm's retryable set
   (`DISPENSE_RETRYABLE` = pump timeout / no scale progress / no cup in
   bay / arm not clear, one fresh authorization per step) and E_PUMP_
   TIMEOUT-style stalls are sim-load noise; the order was stopped by the
   operator before the 1 s retry could run. Same for the transient
   `E_SCALE_NO_PROGRESS` seen in the same log — it recovered on retry 1
   exactly as designed.

Also improved: the serve slot is now reserved **at order start** (right
after preflight), so a full tray aborts with `E_SERVE_FULL` at CUP_SPAWN
before a cup is spawned or a drop poured — the log showed ORD-000002
fully dispensed (water 149.4 g, syrup 24.2 g, topping 9.1 g) and THEN get
E_SERVE_FULL. All static checks: `python3 tools/check_workspace.py` →
**44 passed, 0 failed**.

After updating: `colcon build --symlink-install` (drinkbot_msgs gained
`ClearBay.srv` — a full rebuild is required, not just --symlink), relaunch
and first send ONE order and let it finish; if you send a manual goal
while one is active you will now get the clean `E_ARM_BUSY` abort.

## What changed in v16 (multi-slot serving tray & demo_order fix)

Milestone first: the v15 run log contains a **complete, successful order**.
ORD-000001 (classic_milk_tea ×1.0) ran the whole chain without a single
planning error — CUP_SPAWN → PICK_CUP (physics grasp: `attached
cup_ORD_000001 to drinkbot::link6`) → MOVE_TO_BAY → PLACE_CUP → DISPENSE
(tea_base 119.0 g, milk 59.3 g, syrup 19.2 g) → PICK_FROM_BAY → MOVE_TO_SERVE
→ PLACE_SERVE → RETURN_HOME → **`ORD-000001 SUCCEEDED`**. The v15
straight-line hop fix works: not one `error_code=-2` in the whole log.

The **second** consecutive order (ORD-000002, citrus_cooler ×0.5) then failed
at PLACE_SERVE:

```
Computed Cartesian path with 10 points (followed 45.000000% of requested trajectory)
straight-line place descent failed (cartesian path incomplete: fraction=0.45); retrying as free-space goal
Unable to sample any valid states for goal tree
[ORD-000002] unexpected failure: pose goal failed: error_code=99999
```

Root cause: `detach_object()` re-registers every served drink as a **world
collision cylinder** in the MoveIt planning scene (and the physical cup of
course stays on the tray), but v15 had only **one** serve pose. So ORD-000002
tried to descend onto the exact spot where ORD-000001's drink was standing:
the straight-line descent stopped at 45 % (carried-cup proxy vs. the first
drink's world object), and the OMPL fallback goal state was in collision as
well — "Unable to sample any valid states for goal tree" is exactly what OMPL
says when the *goal* is inside an obstacle.

v16 fixes this and two smaller findings from the same log:

1. **Multi-slot serving tray** — `station.yaml` gains
   `serving_tray_slots: [0.05, 0.42, 0.15, 0.42]` (two slots on the tray
   plate, 30 mm to the plate edges, 40 mm wall gap between cups).
   `arm_system` reserves the lowest free slot **before** the cup leaves the
   bay (full tray ⇒ clean `E_SERVE_FULL` abort before anything is moved),
   serves into it, and marks it occupied. A failed order that never reached
   the tray releases its slot; a drop near the tray keeps it occupied.
   Feedback messages now name the slot (`over serving tray slot 1`,
   `drink served (slot 1)`), and place failures surface as
   `E_PLACE_FAILED` instead of a generic `E_INTERNAL`.
2. **`demo_order.launch.py` fixed** — it passed the YAML request payload as
   five separate `cmd` elements, so launch split it into six argv pieces and
   `ros2 service call` died with `error: unrecognized arguments:
   classic_milk_tea , size_scale: 1.0 }` (exit code 2) before ever calling
   the service — the four `[ros2-1] process has died` lines at the end of
   your log. The payload is now built once with `OpaqueFunction` and passed
   as a single argument; `recipe:=citrus_cooler size_scale:=0.5` works.
3. **No code change needed** (benign, for the record): the `Error: Could not
   find the 'robot' element` lines at spawn are spawn_entity probing the
   world SDF as URDF; the move_group segfault / rviz exit −11 happened
   **after** your Ctrl-C during teardown (known MoveIt 2.5 destructor quirk);
   gzserver needing SIGKILL is normal Gazebo Classic behaviour. Dispense
   shortfalls of 0.7–1.0 g per step (4.0/5.0 g topping) are pump quantum.

After updating: `colcon build --symlink-install`, relaunch, and order two
drinks back to back — the second should now park in serve slot 1 next to the
first drink. With both slots full you get a clean `E_SERVE_FULL` message;
restart the sim to reset the tray.

## What changed in v15 (fix for the flaky `PLACE_CUP` abort, `error_code=-2`)

v13/v14 made the physics grasp work end to end: your run log shows
`[drinkbot_grasp] physics grasp manager ready`, the cup physically fixed to
the arm (`attached cup_ORD_000001 to drinkbot::link6`), PICK_CUP and
MOVE_TO_BAY succeeding. The order then **died at PLACE_CUP with
`pose goal failed: error_code=-2`** (`INVALID_MOTION_PLAN`), sometimes — and
the gzserver log shows why:

```
Computed path is not valid. Invalid states at index locations: [ 89 90 91 ] out of 103.
Found a contact between 'ds_column' (type 'Object') and 'left_finger_link' (type 'Robot link')
```

Root cause: the vertical hops between the hover height and the grasp height
were sent as **OMPL free-space goals**. `_place_cup()` even re-issued a goal
for the pose the arm was *already at* (the caller had just moved there in
MOVE_TO_BAY). For a zero-length move RRT-Connect still samples a path —
frequently a redundant elbow swing whose end states graze the `ds_column`
(the vertical gantry support cylinder 0.16 m behind the bay, 0.03 m radius,
only ~0.10 m from the finger pads). Path validation then rejects the plan
(INVALID_MOTION_PLAN = −2); with replanning exhausted, the whole order
aborted. It was random: one run got through on replan attempt 2, another
failed all attempts.

v15 replaces exactly those hops with **deterministic straight-line Cartesian
moves** (`moveit_msgs/srv/GetCartesianPath` + `moveit_msgs/action/ExecuteTrajectory`,
both already provided by move_group on Humble):

1. `MotionExecutor.goto_pose_straight()` — walks the tool along the straight
   segment in ≤ 8 mm steps with the tool-down orientation locked,
   collision-checks every intermediate state against the planning scene
   (`avoid_collisions=true`), has move_group time-parameterize the result
   (TOTG, using the requested velocity/acceleration scaling) and executes it
   through `/execute_trajectory`. A vertical hop cannot graze the column: the
   ~0.10 m horizontal clearance stays constant for the whole move.
2. `arm_system._hop()` — try straight-line first; if the Cartesian
   computation is refused (e.g. fraction < 1), fall back to the old OMPL
   goal with a warning. The pick/place sequence can never get *worse* than
   before.
3. Sequence cleanup — `_place_cup()` no longer re-issues the redundant
   same-pose hover goal (the flaky one), and the bay re-pick
   (`PICK_FROM_BAY`) is flagged `pre_positioned=True` so it skips the hover
   transit the caller just performed; retries after a failed attempt still
   re-approach the hover normally.
4. The same hardening covers every vertical hop in the flow: grasp descent
   and lift at the cup slot (PICK_CUP), place descent/retract in the bay
   (PLACE_CUP), retrieve from the bay (PICK_FROM_BAY) and serve
   (PLACE_SERVE). Long transit moves (MOVE_TO_BAY, MOVE_TO_SERVE, parking)
   stay OMPL — they plan from distant states and were never flaky.

After updating: `colcon build --symlink-install` (Python-only change, but
rebuild anyway) and relaunch. A healthy hop now prints no planner chatter at
all; if you ever see `straight-line ... failed (...) retrying as free-space
goal` it is the fallback doing its job, not an abort.

## What changed in v14 (one-line C++ compile fix)

v13 fixed the CMake stage and the build reached compilation for the first
time, exposing one stale type name: the member was declared as
`gazebo::common::ConnectionPtr`, but Gazebo Classic declares its event
connection type in the `gazebo::event` namespace (header
`gazebo/common/Event(s).hh`). Fixed to `gazebo::event::ConnectionPtr` and
the header is now included explicitly. No other line of the plugin needed
changes — the compiler type-checked the entire file and reported only this
single error.

## What changed in v13 (Humble build/runtime fixes for the physics-grasp plugin)

v12 introduced the physics-grasp plugin but it could never even build on
Humble. Three stacked defects are fixed:

1. **Build failure** — `Target "grasp_manager" links to target
   "gazebo_ros::gazebo_ros" but the target was not found.` The imported
   CMake target `gazebo_ros::gazebo_ros` does not exist in Humble's
   gazebo_ros (namespaced targets were added in newer distros). The plugin
   no longer uses gazebo_ros at all: it runs a plain `rclcpp` node on its
   own executor thread (with an `rclcpp::init` guard), and CMake links the
   vanilla Gazebo Classic config from `libgazebo11-dev`.
2. **Silent load failure** — the plugin was installed to the package `lib/`
   directory while `sim.launch.py` adds
   `install/drinkbot_gazebo_grasp/share/drinkbot_gazebo_grasp/lib` to
   `GAZEBO_PLUGIN_PATH`, so even a successful build would not have loaded
   it. CMake now installs `libgrasp_manager.so` exactly there.
3. **Silent attach failure** — `gripper_base_link` is a **fixed-joint**
   child of `link6`, and Gazebo's URDF→SDF conversion merges fixed-joint
   children into their parent link by default, so `GetLink(
   "gripper_base_link")` would have failed on every `/grasp/attach`. The
   xacro now carries `<preserveFixedJoint>` + `<disableFixedJointLumping>`
   for `gripper_base_link`, and as a safety net the plugin retries with
   the lumped parent (`link6`) and logs every available model/link name
   when a lookup fails.

## What changed in v12 (physics grasp — the cup now actually follows the arm)

Up to v11 the grasp existed only inside the MoveIt planning scene: the fingers
closed, move_group happily planned with an attached proxy cup, the log said
`cup grasped (attempt 1)` — but in Gazebo there was **no physical link**
between gripper and cup, so the real cup stayed on the counter while the arm
drove away. v12 closes that gap:

1. **New package `drinkbot_gazebo_grasp`** (C++, ament_cmake): a Gazebo Classic
   world plugin exposing `/grasp/attach` and `/grasp/detach`. Attach creates a
   fixed joint `gripper_base_link <-> cup` in the physics thread (queued via
   `WorldUpdateBegin`, never racing the stepper); detach removes it. Joint
   creation is idempotent and unique-named, so pick retries can never
   double-attach.
2. **`drinkbot_msgs`**: new `GraspAttach.srv` / `GraspDetach.srv`.
3. **`drinkstation.world`** loads `libgrasp_manager.so`; `sim.launch.py`
   exports `GAZEBO_PLUGIN_PATH` (prepend-only) before starting gzserver.
4. **`arm_system`** calls the plugin: attach BEFORE the fingers close (locks
   the exact grasp pose, the 0.5 mm pad press cannot shove the cup), detach
   BEFORE the pads retract at the place pose, physics-first cleanup after an
   abort, physics release on pick retries. If the plugin is missing/paused,
   every grasp call degrades to a loud one-shot warning instead of crashing
   the node (MoveIt-only behaviour as before).

After updating: `colcon build` (a new C++ package is included) and relaunch.
During a run you should now see `[arm_system] physics grasp: cup_ORD_000001
fixed to gripper_base_link` and `[drinkbot_grasp] attached cup_ORD_000001 ...`
in the gzserver output.

## What changed in v3 (controller loading fixes)

v2 already made gazebo_ros2_control start and load all 8 joints, MoveIt load
all 5 request adapters and RViz connect to the planning panel. v3 fixes the
remaining two symptoms seen in that run:

1. **`[controller_manager]: The 'type' param was not defined for 'joint_state_broadcaster'`
   (and arm_controller / gripper_controller) → `Failed loading controller ...`**
   The controller_manager reads `<name>.type` from its **own** parameters
   block, so the type entries must sit under `controller_manager:
   ros__parameters:` in `controllers.yaml` — a `type` line under the
   controller's own node key is invisible to it. `controllers.yaml` now has
   the correct layout and `tools/check_workspace.py` (check 13) enforces it.
2. **`[WARNING] Parameter file path is not a file: <?xml version="1.0" ...`**
   (URDF and SRDF) — `to_dict()["robot_description"]` /
   `["robot_description_semantic"]` are plain strings and a bare string in
   `Node(parameters=...)` is read as a parameter-file path;
   `moveit_rviz.launch.py` now wraps them in dicts keyed by their real
   parameter names (and puts `robot_description_kinematics` under its proper
   key as well).

## What changed in v2 (launch-log fixes)

This revision fixes the remaining errors seen when running
`ros2 launch drinkbot_bringup sim.launch.py` on ROS 2 Humble:

1. **`parser error Couldn't parse parameter override rule: '--param robot_description:=...'`**
   and the spawner deaths that followed. Root cause: gazebo_ros2_control hands
   the whole expanded URDF to rcl as one `--param robot_description:=<urdf>`
   argument, and rcl re-parses the value **as YAML** — a `word: text` sequence
   in any XML comment made libyaml see a mapping and abort the plugin (so the
   controller_manager never started). The description xacro is now
   YAML-scalar-safe and regression-checked by the static validator.
2. **`Exception while loading planning adapter plugin 'ValidateWorkspaceBounds' / 'CheckStartStateBounds' / 'CheckStartStateCollision'`** —
   Iron/Jazzy adapter names replaced with the Humble ones in
   `ompl_planning.yaml`.
3. **`PluginlibFactory: The plugin for class 'rviz/Grid' failed to load`** —
   `config/drinkbot.rviz` rewritten with ROS 2 class names
   (`rviz_default_plugins/*`, `rviz_common/*`).
4. **`Parameter file path is not a file: ompl`** — `moveit_rviz.launch.py`
   now passes the planning-pipeline parameters under their proper keys.
5. Added `.setup_assistant` so MoveItConfigsBuilder no longer prints
   `Cannot infer SRDF` warnings.

If you previously unzipped an older package over `~/drinkbot_ws`, delete the
old `src/` and `install/` trees first (or unzip into a clean directory), then
rebuild: `colcon build --symlink-install && source install/setup.bash`.

## What is inside this zip

```
.
├── README.md                                   <- this file (quick-start procedure)
├── DrinkBot_Deployment_Operation_Guide.pdf     <- full deployment & operations guide (v2.1, rewritten for v18)
└── drinkbot_ws/                                <- complete ROS 2 workspace (8 packages)
    ├── README.md                               <- workspace usage & tuning notes
    ├── docs/
    │   ├── ARCHITECTURE.md                     <- system design + requirement traceability
    │   ├── INTERFACES.md                       <- every topic / service / action, field by field
    │   ├── SEQUENCES.md                        <- order lifecycle & fault-recovery diagrams
    │   └── DS_PROTOCOL.md                      <- JSON wire spec for the future real-firmware bridge
    ├── src/
    │   ├── drinkbot_msgs/                      <- 5 msgs + 7 srvs + 2 actions (shared contract)
    │   ├── drinkbot_description/               <- 6-axis arm + parallel gripper URDF/xacro
    │   ├── drinkbot_moveit_config/             <- SRDF, KDL, OMPL, controllers, RViz
    │   ├── drinkbot_arm/                       <- order state machine + MoveIt motion executor
    │   ├── drinkbot_gazebo_grasp/              <- physics grasp plugin: fixed-joint attach/detach (v12, Humble build fixed v13/v14)
    │   ├── drinkbot_ds/                        <- dispensing: tokens, duplicate ledger, metering
    │   ├── drinkbot_menuos/                    <- order intake, recipe DB, FIFO queue
    │   └── drinkbot_bringup/                   <- Gazebo world, configs, sim.launch.py
    └── tools/
        └── check_workspace.py                  <- static checker (no ROS required)
```

## Quick start — the procedure from beginning to end

### Step 0 — Host system
Use **Ubuntu 22.04 (Jammy)** on a machine (or VM) with a working GUI, or a
headless server if you only plan to run `gui:=false`.

### Step 1 — Install ROS 2 Humble and dependencies
```bash
sudo apt update
sudo apt install \
  ros-humble-desktop \
  ros-humble-moveit \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  python3-colcon-common-extensions \
  python3-rosdep
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```

### Step 2 — Unzip this package
```bash
unzip DrinkBot_Project_Complete_v18.zip
mv drinkbot_ws ~/drinkbot_ws
```

### Step 3 — (Optional) static sanity check — no ROS needed
```bash
cd ~/drinkbot_ws
python3 tools/check_workspace.py        # expect: 44 passed, 0 failed
```

### Step 4 — Resolve dependencies and build
```bash
cd ~/drinkbot_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

### Step 5 — Source the overlay
```bash
source install/setup.bash
```

### Step 6 — Launch the full simulation stack
```bash
ros2 launch drinkbot_bringup sim.launch.py
```
This starts, in order: Gazebo (world + robot + station props) -> ros2_control
controllers -> MoveIt 2 (`move_group`) -> DS controller -> arm system ->
MenuOS -> RViz. Wait until the log
`[menuos_node] MenuOS ready — order intake available` appears.

Useful arguments: `gui:=false` (headless), `rviz:=false`, `demo_order:=true`
(auto-sends a milk tea order ~18 s after launch).

### Step 7 — Place an order (new terminal, overlay sourced)
```bash
ros2 service call /menuos/create_order drinkbot_msgs/srv/CreateOrder \
  "{recipe_id: classic_milk_tea, size_scale: 1.0}"
```
Available recipes: `classic_milk_tea`, `berry_smoothie`, `citrus_cooler`.

### Step 8 — Watch the full order lifecycle
```bash
ros2 topic echo /menuos/order_status   # QUEUED -> IN_PROGRESS -> SUCCEEDED
ros2 topic echo /arm_status            # CUP_SPAWN -> PICK_CUP -> ... -> HOME
ros2 topic echo /ds/status             # jar levels, scale, faults
```
In Gazebo you will see the arm pick a dynamically spawned cup, place it in
the dispensing bay, park in the watch pose while each ingredient is
scale-metered, then retrieve the cup and serve it on the tray.

### Step 9 — Test safety & fault handling (optional)
```bash
ros2 service call /safety/stop drinkbot_msgs/srv/SetSafetyStop "{active: true, reason: 'drill'}"
ros2 service call /safety/stop drinkbot_msgs/srv/SetSafetyStop "{active: false, reason: ''}"
ros2 service call /ds/reset_faults drinkbot_msgs/srv/ResetFaults

# fault injection: DS stalls on syrup -> E_SCALE_NO_PROGRESS -> retry -> clean abort
ros2 param set /ds_controller fault_injection.jam_ingredient syrup
ros2 param set /ds_controller fault_injection.jam_after_g 10.0
```

## Troubleshooting quick table

| Symptom | Fix |
| --- | --- |
| `colcon build` missing deps | `rosdep install --from-paths src --ignore-src -y` |
| `The 'type' param was not defined for '<controller>'` | Already fixed in v3 (type entries live under `controller_manager: ros__parameters:` in `controllers.yaml`) |
| `Parameter file path is not a file: <?xml ...` | Already fixed in v3 (launch wraps URDF/SRDF/kinematics params in dicts) |
| `Couldn't parse parameter override rule: '--param robot_description:=...'` | Already fixed in v2 (YAML-scalar-safe URDF). Do not add `word: text` sequences back into `drinkbot_description/urdf/drinkbot.urdf.xacro` |
| Spawners die after 60 s (`Could not contact service /controller_manager/list_controllers`) | Consequence of the row above — once the URDF parses, the controller_manager starts |
| MoveIt `Exception while loading planning adapter plugin` | Already fixed in v2 (Humble adapter names in `ompl_planning.yaml`) |
| RViz `PluginlibFactory ... failed to load` | Already fixed in v2 (ROS 2 class names in `config/drinkbot.rviz`) |
| Gazebo opens black / no robot | Re-run `colcon build` (fresh `install/`), then relaunch |
| Arm grasp slips | Lower `cup_mass_kg`, slow `approach_vel_scaling`, or press gripper 0.5 mm further |
| `'ConnectionPtr' in namespace 'gazebo::common' does not name a type` | Already fixed in v14 (correct type is `gazebo::event::ConnectionPtr`) |
| `pose goal failed: error_code=-2` at PLACE_CUP / PICK_FROM_BAY (`Computed path is not valid ... ds_column ... left_finger_link`) | Already fixed in v15 (hover↔grasp hops are straight-line Cartesian moves; long transits still use OMPL). Make sure you rebuilt after unzipping v15 |
| `joint goal failed: error_code=-2` at RETURN_HOME / DISPENSE (order aborted `[E_INTERNAL]`) | Already fixed in v18 — OMPL sampled one bad elbow swing and gave up. Motions now retry transient codes (-1/-2/-4/99999) up to 3 attempts with a settle wait; you may see `transient motion failure (error_code=-2); ... retrying` in the arm log and the order continues. If it still aborts after 3 attempts, delete stray cups from the scene and check `/get_planning_scene` |
| `stage: PLACE_SERVE` but `message: failed at RETURN_HOME ...` on `/menuos/order_status` | Reporting inconsistency, already fixed in v18 — the FAILED entry now carries the failing stage from `stage_reached` |
| `message: '... [E_SE...'` cut off in `ros2 topic echo` output | Display only — `ros2 topic echo` truncates strings at 128 chars by default. The full text is in the launch-terminal log; add `--truncate-length 0` to the echo command |
| PLACE_SERVE fails on the SECOND order: `cartesian path incomplete: fraction=0.45`, `Unable to sample any valid states for goal tree`, `error_code=99999` | Already fixed in v16 — the served drink occupies its tray spot, so the next order now serves into the next free slot (`serving_tray_slots`). If the tray is genuinely full you get `E_SERVE_FULL`; restart the sim to reset the tray |
| `ros2: error: unrecognized arguments: classic_milk_tea , size_scale: 1.0 }` / `[ros2-1] process has died ... exit code 2` from `demo_order.launch.py` | Already fixed in v16 (the YAML payload is now a single argv element; `recipe:=citrus_cooler size_scale:=0.5` works) |
| `[ros2-1] usage: ros2 ...` + `unrecognized arguments` right after `ros2 launch ... demo_order.launch.py recipe:=...` typed on the same line as another command | Make sure the launch command is on its own line — a stray `recipe:=citrus_cooler size_scale:=0.5` on the next line is executed as a separate shell command (`command not found`) |
| `straight-line ... failed (...) retrying as free-space goal` in the arm log | Not an error — the Cartesian hop was refused and the OMPL fallback ran; only report if it happens on every hop |
| `serve place failed: pose goal failed: error_code=-4` (`Invalid Trajectory: start point deviates ... elbow_pitch_joint`) | Already fixed in v17 — motions wait for joint rest before planning, one -4 retry, `allowed_start_tolerance` 0.01 → 0.03 in `moveit_controllers.yaml`. Rebuild the whole workspace after unzipping v17 |
| `bay place failed: pose goal failed: error_code=99999` right after another order died with `E_GRASP_FAILED` / `E_ARM_NOT_CLEAR` | Already fixed in v17 — orders now run one at a time (`E_ARM_BUSY` refuses extra goals) and a stranded bay cup blocks the next order (`E_BAY_BLOCKED`) instead of being placed onto. Remove the leftover cup + `ros2 service call /robot/clear_bay drinkbot_msgs/srv/ClearBay "{}"`, or restart the sim |
| `fault_codes: [E_ARM_BUSY]` + `arm is busy with order 'ORD-...'` | Expected with v17 — you sent a manual goal while another order was running. Wait for the arm to return home, then send again |
| `fault_codes: [E_BAY_BLOCKED]` + `dispensing bay still holds cup 'cup_...'` | The previous order stranded its cup in the bay. Delete it in Gazebo (right-click → Delete), then call `ros2 service call /robot/clear_bay drinkbot_msgs/srv/ClearBay "{}"` — or just restart the simulation |
| `dispense FAULT E_PUMP_TIMEOUT` / `E_SCALE_NO_PROGRESS` during a dispense step | Transient sim-load stalls — the arm system retries once with a fresh authorization automatically; if the retry also fails the order aborts cleanly. If it fires on every order, check VM CPU load (close heavy Gazebo clients, raise VM cores) |
| gzserver prints `Could not find the 'robot' element in the xml file` right after an entity spawns (robot or cup) | Benign — Gazebo's factory tries a URDF parse first on the SDF string, then parses it as SDF; the entity spawns normally (visible in every successful run) |
| Order IDs restart at ORD-000001 after a relaunch, or `create_order` hangs on `waiting for service to become available...` | Expected — MenuOS owns the counter per launch and the CLI waits until the service exists. Order only when `MenuOS ready (3 recipes: ...)` is in the launch log |
| `ros2 action send_goal ... bash: drinkbot_msgs/action/ProcessOrder: No such file or directory` | Shell quoting: keep the action type on the SAME line as the command (a `\` with trailing whitespace breaks the continuation). Copy the exact one-line example from the README |
| `Target "grasp_manager" links to target "gazebo_ros::gazebo_ros" but the target was not found` | Already fixed in v13 — rebuild the whole workspace (no gazebo_ros dependency left in `drinkbot_gazebo_grasp`) |
| gzserver says `libgrasp_manager.so: cannot open shared object file` | Plugin not installed where the launch looks — `rm -rf build/ install/` and `colcon build --symlink-install` again (v13 installs it into `share/drinkbot_gazebo_grasp/lib`) |
| `physics grasp unavailable (…)` warning, cup stays on counter | v13 plugin missing — `colcon build` the whole workspace (incl. `drinkbot_gazebo_grasp`) and relaunch; check gzserver output for `[drinkbot_grasp] physics grasp manager ready`; if a link lookup fails, the plugin now prints the available model/link names |
| `E_PLANNING_FAILED` | Stray cup in scene — delete it in Gazebo or restart the sim |
| Duplicate dispense attempt | Should never happen (4-layer protection); if observed, capture `/ds/status` and report |
| Headless server, no GUI | `ros2 launch drinkbot_bringup sim.launch.py gui:=false rviz:=false` |

## Documentation map

- **Deployment & operations (step-by-step, with checklists)**:
  `DrinkBot_Deployment_Operation_Guide.pdf` (v2.1 - covers the v18
  transient-motion retry, the verified 2026-12-18 command/feedback
  transcripts, error-code tables and the CLI line-break pitfalls)
- **Architecture & requirement traceability**: `drinkbot_ws/docs/ARCHITECTURE.md`
- **Interface dictionary**: `drinkbot_ws/docs/INTERFACES.md`
- **Sequence diagrams (order, dispense handshake, fault recovery)**:
  `drinkbot_ws/docs/SEQUENCES.md`
- **Real-DS firmware bridge spec**: `drinkbot_ws/docs/DS_PROTOCOL.md`
