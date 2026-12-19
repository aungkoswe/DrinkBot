# DrinkBot Architecture

## 1. Goals and requirement traceability

The architecture implements the three independent systems of the product
brief with ROS 2 Humble as the middleware. Each numbered requirement maps
to concrete code:

| # | Requirement | Where it lives |
| --- | --- | --- |
| 1 | Robotic-arm intelligence with ROS 2 | `drinkbot_arm` (Python nodes) over `drinkbot_description` + `drinkbot_moveit_config` |
| 2 | Motion planning, gripper control, object handling, positioning, sequences | `drinkbot_arm/motion_executor.py` (MoveIt 2 `MoveGroup` action, `FollowJointTrajectory` gripper), `arm_system.py` stage machine |
| 3 | MenuOS integration: receive instructions, execute, return real-time status | `drinkbot_menuos` (order intake + FIFO queue) → `ProcessOrder` action; `/menuos/order_status`, `/arm_status`, action feedback |
| 4 | DS controller software receiving structured payloads | `drinkbot_ds/ds_controller.py`; payload contract in `drinkbot_msgs` + `ds_protocol.py` (JSON spec for firmware) |
| 5 | DS-side activation of pumps/valves per prescribed quantities | metered dispensing loop driven by `quantity_g` and calibrated `flow_g_per_s` per jar |
| 6 | Bidirectional DS comms: jar presence, authorization, quantity measurement, completion acks, fault reporting | `/ds/verify_jar`, `/ds/authorize` (one-time token), dispense feedback (scale), action result ack, `/ds/status` + `fault_code`s |
| 7 | Coordination, synchronization, duplicate-dispense prevention | dispense handshake (see `SEQUENCES.md`): arm-clear gate + cup-in-bay gate, single-use tokens, `(order_id, step_seq)` completion ledger |
| 8 | Collision-aware motion, fault handling, recovery, safety systems | MoveIt planning scene built from `station.yaml`; retry policies; `OrderAborted` unwind + best-effort re-home; `/safety/stop` service + latched `/safety/stop_state` interlock |
| 9 | Modular architecture for expansion & continuous operation | interface-first design: MenuOS/Arm/DS communicate only through `drinkbot_msgs`; recipes/jars are YAML-configurable; MenuOS queues orders while busy |
| 10 | Simulation, testing, commissioning, optimization | full Gazebo Classic simulation; fault injection params; `tools/check_workspace.py`; tuning notes in `README.md` |

## 2. System decomposition

```
MenuOS (drinkbot_menuos)                Robotic Arm System (drinkbot_arm)
────────────────────────                ─────────────────────────────────
create_order service                    ProcessOrder action server
recipe DB (recipes.yaml)                ├── motion executor (MoveIt 2)
FIFO order queue (continuous op)        ├── gripper control (FJT action)
status feed publisher                   ├── planning scene (station.yaml)
                                        ├── cup spawn/pick/place logic
                                        └── safety service /safety/stop
            │                                     │        │
            │  /robot/process_order (action)      │        │ authorize/dispense/verify
            └────────────────────────────────────►│        ▼
                          feedback/result         │   Dispensing System (drinkbot_ds)
                                                  │   ├── virtual jars/pumps/valves/scale
                                                  │   ├── one-time authorization
                                                  │   ├── completion ledger (no dupes)
                                                  │   ├── fault latch + reset
                                                  │   └── safety interlock subscriber
```

Package dependency graph (all dependencies point "upward" toward the
interface package, keeping the systems swappable):

```mermaid
graph TD
    bringup[drinkbot_bringup<br/>world, configs, launch] --> arm[drinkbot_arm]
    bringup --> ds[drinkbot_ds]
    bringup --> menuos[drinkbot_menuos]
    bringup --> mvit[drinkbot_moveit_config]
    bringup --> desc[drinkbot_description]
    arm --> mvit
    arm --> ds
    arm --> msg[drinkbot_msgs]
    ds --> msg
    menuos --> msg
    mvit --> desc
    desc --> msg
```

## 3. Runtime node graph

| Node | Package | Subscribes | Publishes | Servers | Clients |
| --- | --- | --- | --- | --- | --- |
| `move_group` | moveit_ros_move_group | `/joint_states`, `/monitored_planning_scene` | planning topics, `/monitored_planning_scene` | `/move_action`, `/apply_planning_scene`, ... | `arm_controller/follow_joint_trajectory`, `gripper_controller/follow_joint_trajectory` |
| `ds_controller` | drinkbot_ds | `/arm_status`, `/safety/stop_state`, `/station/bay_cup` | `/ds/status` | `/ds/dispense` (action), `/ds/authorize`, `/ds/verify_jar`, `/ds/reset_faults` | — |
| `arm_system` | drinkbot_arm | `/joint_states` | `/arm_status`, `/station/bay_cup`, `/safety/stop_state` | `/robot/process_order` (action), `/safety/stop` | `/move_action`, gripper FJT, `/ds/*`, `/spawn_entity`, `/apply_planning_scene` |
| `menuos` | drinkbot_menuos | arm feedback/result | `/menuos/order_status` | `/menuos/create_order` | `/robot/process_order` |
| `controller_manager` (inside Gazebo) | gazebo_ros2_control | controller commands | `/joint_states`, controller actions | `arm_controller/follow_joint_trajectory`, `gripper_controller/follow_joint_trajectory` | hardware (Gazebo joints) |

## 4. Key design decisions

### 4.1 Interface-first three-system split
MenuOS, the arm system and the DS share **no code**, only the
`drinkbot_msgs` contract. This is what makes the three systems
independently replaceable: a real MenuOS platform replaces
`drinkbot_menuos` by calling `/menuos/create_order` (or a REST/MQTT
bridge in front of it); a real DS replaces `drinkbot_ds` by implementing
the same action/services; a real arm replaces the description + MoveIt
config while `drinkbot_arm` keeps working (it only assumes a
`FollowJointTrajectory` controller and a `tool0` TCP frame).

### 4.2 Recipe resolution happens in MenuOS
The `ProcessOrder` goal carries explicit, size-scaled steps
(`"water:150.0"`). The arm system never needs recipe knowledge, which
keeps menu changes out of the robot software — the brief's "MenuOS ...
recipes, ingredient quantities, workflow orchestration" boundary.

### 4.3 Duplicate-dispense prevention is layered (req. 7)
1. **MenuOS** serializes orders (FIFO queue) — one order on the robot at
   a time, steps sequenced strictly in order.
2. **The arm** requests one authorization per step, in order, and submits
   exactly one dispense goal per token.
3. **The DS** binds each authorization to `(order_id, step_seq)` via a
   single-use, expiring token (HMAC-hash based), and keeps a completion
   ledger: any repeated `(order_id, step_seq)` — crash recovery replay,
   double-tap, retry storm — is refused with `E_DUPLICATE_BLOCKED` and
   echoes the original measured quantity.
4. **The DS** additionally refuses to dispense unless a cup is present in
   the bay (`/station/bay_cup` handoff topic) and the arm is parked in
   its `DISPENSE` watch stage (`/arm_status`).

### 4.4 Motion safety (req. 8)
* The whole station (counter, jars, rack, cup tube, gantry, nozzles,
  tray) is pushed into the MoveIt planning scene from `station.yaml`, so
  every planned motion is collision-aware.
* Approach (grasp/place) moves run at `approach_vel_scaling = 0.15`.
* The cup is registered as a collision object and attached to the
  gripper while carried, so the planner keeps the cup clear of the
  gantry.
* Pick failures retry with re-planning (`pick_retries`), dispense faults
  retry once for transient codes only, and everything else unwinds the
  sequence through `OrderAborted`: planning-scene cleanup, gripper open,
  best-effort re-home, fault codes reported to MenuOS.

### 4.5 Safety interlock chain (req. 8)
`/safety/stop` (service) → `/safety/stop_state` (latched topic) is the
single source of truth: the arm cancels in-flight MoveIt/gripper goals
and reports `ESTOPPED`; the DS closes pumps/valves, aborts any dispensing
and latches `E_SAFETY_STOP` (only `/ds/reset_faults` clears it).
Release re-homes the arm. External equipment safety systems (light
curtain, E-stop relay) plug in by publishing `safety/stop_state`.

### 4.6 Fault taxonomy
| Fault | Source | Class | Recovery |
| --- | --- | --- | --- |
| `E_JAR_MISSING` / `E_JAR_LOW` / `E_JAR_EMPTY` | DS | latched | operator refills/reseats jar + `/ds/reset_faults` |
| `E_UNKNOWN_INGREDIENT` | DS | latched | config fix + reset |
| `E_VALVE_STUCK` | DS | latched | maintenance + reset |
| `E_SAFETY_STOP` | DS+Arm | latched | release stop + reset |
| `E_AUTH_INVALID` / `E_AUTH_EXPIRED` | DS | transient | new authorization (automatic) |
| `E_DUPLICATE_BLOCKED` | DS | by design | never retried — correct behaviour |
| `E_NO_CUP_IN_BAY` / `E_ARM_NOT_CLEAR` | DS | transient | arm re-places cup, retry |
| `E_PUMP_TIMEOUT` / `E_SCALE_NO_PROGRESS` | DS | transient | one retry, then fail order |
| `E_PLANNING_FAILED` / `E_EXECUTION_FAILED` | Arm | transient | pick retries / replan |
| `E_GRASP_FAILED` | Arm | transient | N pick attempts, then abort |
| `E_CUP_SPAWN_FAILED` | Arm | fatal | order abort |
| `E_RECIPE_UNKNOWN` / `E_BAD_STEPS` | MenuOS/Arm | fatal | order refused |

## 5. Sim → real parity

| Concern | Simulation (this repo) | Commercial deployment |
| --- | --- | --- |
| Arm | URDF + `gazebo_ros2_control` | vendor SDK / hardware controller behind the same `FollowJointTrajectory` interface |
| Gripper | 2 prismatic joints, position control | gripper firmware behind the same interface |
| Cup supply | `spawn_entity` per order (`auto_spawn_cup`) | cup dispenser I/O + feeder logic in `drinkbot_arm` |
| DS hardware | `Jar`/pump loop in `ds_controller.py` | firmware implementing `docs/DS_PROTOCOL.md` frames |
| Jar presence | always-true flag (`Jar.present`) | slot sensors wired into the DS |
| Scale | gaussian noise model | load cell read-out, same tolerance logic |
| Safety | `/safety/stop` service + topic | E-stop relay / safety PLC publishing the same topic |
| Ledger | in-memory dict | persist to NVS/DB keyed `(order_id, step_seq)` |

## 6. Scaling out

* **More jars/ingredients**: parallel arrays in `ds_params.yaml` +
  collision entries in `station.yaml` + visuals in the world file. No
  code changes.
* **Multiple stations**: replicate the bay handoff (`/station/bay_cup`
  per station) and extend the arm stage machine; the DS is per-station
  namespaced (`/ds_station_2/...`).
* **Order persistence / crash recovery**: MenuOS queue → DB; the DS
  ledger already defines the idempotency key a restarted system needs.
* **Hardware-in-the-loop**: replace `Jar` with a driver node on the
  actual controller; keep `ds_protocol.py` as the bridge contract.
