# DrinkBot — Six-Axis Beverage Automation System (ROS 2 Humble + Gazebo Classic 11)

Simulation-first implementation of the three-system beverage automation
architecture: a **six-axis robotic arm** with a parallel gripper, a
simulated **Dispensing System (DS)** with jars/pumps/valves/scale, and a
**MenuOS** stand-in that owns orders and recipes. Everything runs in
Gazebo — no real robot or hardware required.

```
┌────────────────────────┐        ┌───────────────────────────────┐
│        MenuOS          │        │      Robotic Arm System       │
│  orders • recipes •    │  goal  │  MoveIt 2 motion • gripper •  │
│  queue • status feed   ├───────►│  task sequencer • safety      │
└────────────────────────┘        └──────────────┬────────────────┘
                                                 │ authorize / dispense / ack
                                   ┌─────────────▼────────────────┐
                                   │      Dispensing System       │
                                   │  jars • pumps • valves •     │
                                   │  scale • ledger • faults     │
                                   └──────────────────────────────┘
```

## Repository layout

| Package | Role |
| --- | --- |
| `drinkbot_msgs` | Interface contract: 5 msgs, 5 srvs, 2 actions shared by all three systems |
| `drinkbot_description` | Self-contained 6-axis arm + parallel gripper URDF/xacro (primitive geometry, no mesh downloads) |
| `drinkbot_moveit_config` | MoveIt 2 config: SRDF, KDL, OMPL, controllers, RViz |
| `drinkbot_arm` | Order fulfilment state machine, MoveIt motion executor, gripper, planning scene, safety |
| `drinkbot_ds` | DS controller: authorization tokens, duplicate ledger, jar verification, metered dispensing, faults |
| `drinkbot_menuos` | MenuOS stand-in: order intake service, recipe DB, FIFO queue, status feed |
| `drinkbot_bringup` | Gazebo world, controllers, station/recipe/DS configs, `sim.launch.py` |
| `docs/` | Architecture, interface dictionary, sequence diagrams, DS wire protocol |
| `tools/check_workspace.py` | Static consistency checker (no ROS needed) |

Documentation:

* [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) — system design, requirement traceability, safety & fault policy
* [docs/INTERFACES.md](docs/INTERFACES.md) — every topic/service/action, fields and semantics
* [docs/SEQUENCES.md](docs/SEQUENCES.md) — order lifecycle, dispense handshake, fault recovery, safety stop
* [docs/DS_PROTOCOL.md](docs/DS_PROTOCOL.md) — JSON payload spec for the future real-firmware bridge

## Prerequisites

Ubuntu 22.04 (Jammy) with ROS 2 Humble:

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
```

## Build & run

```bash
cd ~/drinkbot_ws
rosdep install --from-paths src --ignore-src -y   # resolves remaining deps
colcon build --symlink-install
source install/setup.bash
```

Start the full stack (Gazebo + controllers + MoveIt + DS + Arm + MenuOS + RViz):

```bash
ros2 launch drinkbot_bringup sim.launch.py
```

Useful launch arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `gui` | `true` | Start gzclient (set `gui:=false` for headless servers) |
| `rviz` | `true` | RViz with the MoveIt planning panel |
| `demo_order` | `false` | Auto-send a classic milk tea order ~18 s after launch |

Place an order (new terminal, with `install/setup.bash` sourced):

```bash
ros2 service call /menuos/create_order drinkbot_msgs/srv/CreateOrder \
  "{recipe_id: classic_milk_tea, size_scale: 1.0}"

# other recipes
ros2 service call /menuos/create_order drinkbot_msgs/srv/CreateOrder \
  "{recipe_id: berry_smoothie, size_scale: 1.5}"
ros2 service call /menuos/create_order drinkbot_msgs/srv/CreateOrder \
  "{recipe_id: citrus_cooler, size_scale: 0.5}"
```

Or send it straight to the arm system (bypassing MenuOS, useful for tests):

```bash
ros2 action send_goal /robot/process_order drinkbot_msgs/action/ProcessOrder \
  "{order_id: ORD-TEST1, recipe_id: manual, size_scale: 1.0, steps: [water:150.0, syrup:25.0]}" \
  --feedback
```

Watch the systems live:

```bash
ros2 topic echo /menuos/order_status   # order lifecycle
ros2 topic echo /arm_status            # arm stage machine
ros2 topic echo /ds/status             # jars, levels, faults
ros2 topic echo /station/bay_cup       # cup-presence handoff signal
```

What you should see: the arm picks a (dynamically spawned) cup from the
cup slot, places it in the DS dispensing bay, parks in a watch pose while
the DS dispenses each ingredient step (scale-metered), retrieves the cup
and serves it on the tray — while MenuOS streams `QUEUED → IN_PROGRESS →
SUCCEEDED` with per-ingredient quantities.

### v18 behavior notes (2026-12-18 field round)

* **Transient `-2` motions auto-retry.** OMPL occasionally samples one
  invalid elbow swing ('Computed path is not valid' → `error_code=-2`), which
  aborted RETURN_HOME / DISPENSE on otherwise-healthy orders. All OMPL and
  Cartesian motions now retry transient codes (-1/-2/-4/99999) up to
  **3 attempts** with a settle wait between tries; the arm log shows
  `transient motion failure (error_code=-2); waiting for joint rest and
  retrying (1/2)` and the order continues. Only a real collision (goal
  genuinely inside geometry) fails all three attempts.
* **`/menuos/order_status` failure entries carry the failing stage** — the
  `stage` field of a FAILED order now matches the `failed at <STAGE>` part
  of the message (previously it kept the last streamed stage, e.g.
  `stage: PLACE_SERVE` with `failed at RETURN_HOME ...`).
* **`create_order` replies `queued at position N` deterministically** —
  N is the 1-based rank in the waiting line read under the queue lock
  (`1` = front of the line; the arm typically starts the order within a
  second, so the very first status you see may already be IN_PROGRESS).
  Previously a race against the FIFO worker made the same situation report
  `0` or `1` nondeterministically.
* **`ros2 topic echo` truncates long strings at 128 characters** by default
  (an `E_SERVE_FULL` message shows as `... [E_SE...`). Display-only: the
  full text is in the launch-terminal log, or add `--truncate-length 0` to
  the echo command.

## Safety & fault handling

```bash
# engage the equipment safety stop (arm cancels motion, DS closes pumps)
ros2 service call /safety/stop drinkbot_msgs/srv/SetSafetyStop "{active: true, reason: 'drill'}"

# release it
ros2 service call /safety/stop drinkbot_msgs/srv/SetSafetyStop "{active: false, reason: ''}"

# clear a latched DS fault (jar missing/low/empty...)
ros2 service call /ds/reset_faults drinkbot_msgs/srv/ResetFaults
```

Fault injection for integration testing — make the DS stall on syrup:

```bash
ros2 param set /ds_controller fault_injection.jam_ingredient syrup
ros2 param set /ds_controller fault_injection.jam_after_g 10.0
```

Then place an order and watch `E_SCALE_NO_PROGRESS` get raised, the arm
retry once, and the order fail cleanly with fault codes if it persists.

## Troubleshooting (Humble-specific pitfalls, already fixed in this tree)

* **`parser error Couldn't parse parameter override rule: '--param robot_description:=...'`**
  from `gazebo_ros2_control`, then all controller spawners die with
  `Could not contact service /controller_manager/list_controllers` — the
  plugin passes the whole expanded URDF to rcl as one `--param` argument and
  rcl re-parses that value **as YAML**. A `word: text` sequence anywhere in
  the URDF (including XML comments, which xacro copies verbatim) turns the
  value into a YAML mapping and aborts the plugin, so the controller_manager
  never starts. The description xacro in this tree is YAML-scalar-safe and
  `tools/check_workspace.py` enforces it (check 3d); read
  `src/drinkbot_description/README.md` before editing that file.
* **`Exception while loading planning adapter plugin 'default_planner_request_adapters/ValidateWorkspaceBounds'`**
  (and `CheckStartStateBounds` / `CheckStartStateCollision`) — those are
  Iron/Jazzy adapter names that do not exist on Humble. This tree ships the
  Humble names (`AddTimeOptimalParameterization`, `ResolveConstraintFrames`,
  `FixWorkspaceBounds`, `FixStartStateBounds`, `FixStartStateCollision`).
* **`PluginlibFactory: The plugin for class 'rviz/Grid' failed to load`**
  (same for `rviz/RobotModel`, `rviz/TF`, `rviz/Marker`, tools and panels) —
  ROS 1 class names. `config/drinkbot.rviz` uses `rviz_default_plugins/*`
  for displays/tools/views and `rviz_common/*` for panels.
* **`[WARNING] Parameter file path is not a file: ompl`** from launch —
  caused by appending `to_dict()["planning_pipelines"]` (a plain list) to
  `Node(parameters=...)`; launch then treats `"ompl"` as a YAML file path.
  `moveit_rviz.launch.py` passes the pipeline name list and the pipeline
  config under their proper parameter keys instead.
* **`[WARNING] Parameter file path is not a file: <?xml version="1.0" ...`**
  (with the whole URDF or SRDF shown) — the same rule one level deeper:
  `to_dict()["robot_description"]` and `["robot_description_semantic"]` are
  plain strings, and a bare string inside `Node(parameters=...)` is read as
  a parameter-file path. The launch file now wraps them in dicts keyed by
  their real parameter names.
* **`[controller_manager]: The 'type' param was not defined for 'arm_controller'`**
  (or `joint_state_broadcaster` / `gripper_controller`), followed by
  `Failed loading controller ...` and the spawner dying — controller_manager
  reads `<name>.type` from **its own** parameters block, so the type entries
  must sit under `controller_manager: ros__parameters:` in
  `controllers.yaml`. A `type` line placed under the controller's own node
  key is invisible to it. This tree ships the correct layout and
  `tools/check_workspace.py` (check 13) enforces it.
* After replacing files in an existing workspace, always rebuild and
  re-source: `colcon build --symlink-install && source install/setup.bash`.

## Known simulation tuning notes

* **Cup grasping** is physics-based (light 50 g cup, μ=80 contacts,
  0.5 mm pad press). If grasps slip on your machine, lower the cup mass
  (`cup_mass_kg`), or slow the approach (`approach_vel_scaling`), or
  increase the press by lowering `gripper_closed_m` by 0.0005 steps.
* **Serving-tray slots (v16)**: the tray holds two place slots
  (`serving_tray_slots` in `station.yaml`, x = 0.05 and 0.15). Each served
  drink stays on the tray — physically in Gazebo **and** as a cylinder in
  the MoveIt planning scene — so every order places into the lowest free
  slot. In v15 the single serve pose made the second consecutive order
  fail at PLACE_SERVE: the carried-cup proxy collided with the first
  drink's world object (cartesian descent stopped at fraction=0.45) and
  the OMPL fallback goal was in collision too ("Unable to sample any
  valid states for goal tree", `error_code=99999`). The tray is full
  after 2 drinks: restart the sim (or clear the cups in Gazebo and
  restart the arm node) to reset the slots.
* **Motion planning split (v15)**: long transits (MOVE_TO_BAY,
  MOVE_TO_SERVE, parking poses) are OMPL free-space goals, while every
  short vertical hop between the hover and the grasp height (grasp
  descent/lift, place descent/retract) is a **straight-line Cartesian
  move** (`compute_cartesian_path` + `execute_trajectory`) with an OMPL
  fallback. Free-space planning of a near-zero-length hop used to sample
  elbow swings that grazed `ds_column` with the fingers and aborted the
  order with `INVALID_MOTION_PLAN` (`error_code=-2`) — the straight hop
  keeps the ~0.10 m clearance constant and is deterministic. If you
  retune station poses, keep `z_hover`/`z_grasp` pairs vertically
  aligned (same x/y) so the straight hop applies.
* **Planning failures** (`E_PLANNING_FAILED` / `E_GRASP_FAILED` with
  `error_code=...`) usually mean the cup ended up somewhere unexpected;
  reset the scene by restarting the sim, or delete the stray cup model
  in Gazebo. A single `straight-line ... failed (...); retrying as
  free-space goal` warning is the v15 fallback working as designed.
* Gazebo Classic is end-of-life upstream but is the simplest, fully
  binary-supported pairing for Humble; the architecture (ros2_control +
  MoveIt + interface contract) ports 1:1 to gz-sim if you migrate.

## Extending

* **Add a recipe**: append to `drinkbot_bringup/config/recipes.yaml`.
* **Add an ingredient/jar**: append to `ds_params.yaml` (jar arrays),
  `station.yaml` (collision objects) and `drinkstation.world` (visuals).
* **Swap in a real DS**: implement the same `drinkbot_msgs` interfaces in
  your firmware bridge; the wire payload spec is in `docs/DS_PROTOCOL.md`.
* **Swap in a real arm**: replace `drinkbot_description` +
  `drinkbot_moveit_config` with your vendor packages; `drinkbot_arm` only
  assumes a `FollowJointTrajectory` controller and a `tool0` TCP frame.
