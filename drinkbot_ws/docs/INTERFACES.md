# DrinkBot Interface Dictionary

Every ROS interface used by the three systems. Types live in
`drinkbot_msgs`. Unless stated otherwise QoS is default (reliable,
volatile).

## Topics

| Topic | Type | Direction | Semantics |
| --- | --- | --- | --- |
| `/robot/process_order` | `drinkbot_msgs/action/ProcessOrder` | MenuOS → Arm | full order fulfilment goal |
| `/menuos/order_status` | `drinkbot_msgs/msg/OrderStatus` | MenuOS → anyone | `QUEUED / IN_PROGRESS / SUCCEEDED / FAILED` lifecycle |
| `/arm_status` | `drinkbot_msgs/msg/ArmStatus` | Arm → DS/anyone | state machine snapshot, 2 Hz heartbeat |
| `/ds/status` | `drinkbot_msgs/msg/DsStatus` | DS → anyone | state, jar levels, faults, 2 Hz |
| `/station/bay_cup` | `std_msgs/String` | Arm → DS | **latched (transient_local)**: Gazebo model name of the cup sitting in the dispensing bay, `""` when empty |
| `/safety/stop_state` | `std_msgs/Bool` | Safety → Arm+DS | **latched (transient_local)**: `true` while the equipment safety stop is engaged |
| `/joint_states` | `sensor_msgs/JointState` | controller_manager → all | arm + finger positions/velocities |

## Services

| Service | Type | Caller | Semantics |
| --- | --- | --- | --- |
| `/menuos/create_order` | `drinkbot_msgs/srv/CreateOrder` | platform/UI/bridge | validate recipe + size, enqueue, returns `order_id` |
| `/ds/authorize` | `drinkbot_msgs/srv/DispenseAuthorize` | Arm | request one-time dispensing token bound to `(order_id, step_seq)`; refuses on latched faults, jar missing/low, duplicates, safety stop |
| `/ds/verify_jar` | `drinkbot_msgs/srv/VerifyJar` | Arm | jar presence + level check (preflight before any motion) |
| `/ds/reset_faults` | `drinkbot_msgs/srv/ResetFaults` | operator | clear latched DS faults |
| `/safety/stop` | `drinkbot_msgs/srv/SetSafetyStop` | operator/system | engage/release the equipment safety stop |
| `/spawn_entity` | `gazebo_msgs/srv/SpawnEntity` | Arm (sim only) | spawn the order's cup at the pick slot |
| `/grasp/attach` | `drinkbot_msgs/srv/GraspAttach` | Arm (sim only, v12) | physics grasp: fixed joint `gripper_base_link <-> cup` in Gazebo |
| `/grasp/detach` | `drinkbot_msgs/srv/GraspDetach` | Arm (sim only, v12) | physics release: remove that fixed joint |

## Actions

| Action | Type | Server | Client | Semantics |
| --- | --- | --- | --- | --- |
| `/robot/process_order` | `drinkbot_msgs/action/ProcessOrder` | `arm_system` | `menuos` | pick cup → bay → dispense all steps → serve → home; feedback streams stage + progress + measured quantities |
| `/ds/dispense` | `drinkbot_msgs/action/DispenseIngredient` | `ds_controller` | `arm_system` | metered dispensing of one ingredient; requires a valid unused token in the goal; feedback streams scale readings |
| `/move_action` | `moveit_msgs/action/MoveGroup` | `move_group` | `arm_system` | collision-aware motion planning + execution |
| `arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | controller_manager | move_group | arm trajectory execution |
| `gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | controller_manager | `arm_system`, move_group | finger trajectory execution |

## Message field reference

### `ProcessOrder.action`
* **Goal**: `order_id` (string), `recipe_id` (string), `size_scale`
  (float64), `steps` (string[], each `"ingredient_id:grams"`,
  already size-scaled by MenuOS).
* **Result**: `success`, `message`, `stage_reached`,
  `dispensed[] (IngredientResult)`, `fault_codes[]`.
* **Feedback**: `stage`, `progress` (0..1), `message`, `dispensed[]`.

### `DispenseIngredient.action`
* **Goal**: `token` (single-use from `/ds/authorize`), `order_id`,
  `step_seq` (uint32), `ingredient_id`, `quantity_g`.
* **Result**: `success`, `dispensed_g` (scale-measured), `fault_code`,
  `message`.
* **Feedback**: `state`, `dispensed_g`, `target_g`, `flow_g_per_s`.

### `ArmStatus.msg`
`state`: `IDLE | EXECUTING | ESTOPPED | FAULT`.
`stage` (while EXECUTING): `CUP_SPAWN | PICK_CUP | MOVE_TO_BAY |
PLACE_CUP | DISPENSE | PICK_FROM_BAY | MOVE_TO_SERVE | PLACE_SERVE |
RETURN_HOME`. Plus `order_id`, `message`, `safety_stop`, `cup_in_bay`,
`cup_model`.

### `DsStatus.msg`
`state`: `IDLE | AUTHORIZED | VERIFYING | GATED | DISPENSING | COMPLETE |
FAULT | SAFETY_STOP`. Plus `jars[] (JarStatus)`, `safety_stop`,
`active_order_id`, `active_step`, `fault_code`, `message`.

### `JarStatus.msg`
`jar_id`, `ingredient_id`, `present`, `level_g`, `capacity_g`,
`flow_g_per_s`, `faults[]`.

### `OrderStatus.msg`
`order_id`, `recipe_id`, `status`, `stage`, `progress`, `message`.

### `IngredientResult.msg`
`ingredient_id`, `requested_g`, `dispensed_g`.

### `CreateOrder.srv`
Request: `recipe_id`, `size_scale`. Response: `accepted`, `order_id`,
`message`.

### `DispenseAuthorize.srv`
Request: `order_id`, `step_seq`, `ingredient_id`, `quantity_g`.
Response: `ok`, `token`, `fault_code`, `message`.

### `VerifyJar.srv`
Request: `jar_id`, `ingredient_id` (ingredient wins if both set).
Response: `ok`, `present`, `level_g`, `capacity_g`, `fault_code`,
`message`.

### `SetSafetyStop.srv`
Request: `active`, `reason`. Response: `ok`, `message`.

### `GraspAttach.srv` (v12, physics grasp)
Request: `model_name` (robot gazebo model), `link_name` (robot link, e.g.
`gripper_base_link`), `object_name` (cup model), `object_link` (empty =
first link). Served by the `drinkbot_gazebo_grasp` world plugin; creates a
fixed joint so the cup physically follows the gripper. Response: `ok`,
`message`.

### `GraspDetach.srv` (v12, physics release)
Request: `object_name`. Removes the joint created by `/grasp/attach`.
Response: `ok`, `message`.

### `ResetFaults.srv`
Response only: `ok`, `message`.

## State enumerations (cross-referenced)

* Arm stage constants are mirrored in
  `drinkbot_arm/drinkbot_arm/arm_system.py` (`STAGE_WEIGHTS` keys) and in
  `docs/ARCHITECTURE.md`.
* DS states/fault codes are defined once in
  `drinkbot_ds/drinkbot_ds/states.py` (`DSState`, `DsFault`,
  `LATCHED_FAULTS`, `TRANSIENT_FAULTS`) and in `docs/DS_PROTOCOL.md`.

## QoS notes

* `/station/bay_cup` and `/safety/stop_state` use **transient_local,
  depth 1**: a DS or operator tool that joins late immediately sees the
  current bay/safety state. Both sides must use the matching latched QoS
  (as the shipped nodes do).
* Action feedback/defaults are reliable; no best-effort streams are used
  because dispensing acknowledgments are safety-relevant.
