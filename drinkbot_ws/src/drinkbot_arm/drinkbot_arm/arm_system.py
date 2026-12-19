#!/usr/bin/env python3
"""DrinkBot Robotic Arm System.

Executes a complete beverage order end to end, driven by the ProcessOrder
action from MenuOS (req. 3):

    CUP_SPAWN -> PICK_CUP -> MOVE_TO_BAY -> PLACE_CUP -> DISPENSE ->
    PICK_FROM_BAY -> MOVE_TO_SERVE -> PLACE_SERVE -> RETURN_HOME

It integrates with the Dispensing System (req. 6/7): jar verification,
one-time dispensing authorization, metered dispense with scale feedback
and completion acknowledgment. Duplicate dispensing is prevented by the
DS-side ledger and by the arm only ever submitting one authorized step at
a time. Collision-aware motion comes from MoveIt 2 + the station planning
scene built here from station.yaml (req. 8). Equipment safety systems are
integrated via /safety/stop (arm + DS interlock, req. 8).

v16: the serving tray has multiple place slots. A served drink stays in
the MoveIt planning scene as a world collision object (so the arm will
not knock it over) and physically on the tray, so every order must place
into a FREE slot -- the v15 single-slot serve pose made the second
order's descent collide with the first drink's proxy (cartesian path
fraction=0.45) and its OMPL fallback goal invalid ("Unable to sample any
valid states for goal tree", error_code=99999).

v17: orders run ONE AT A TIME. rclpy dispatches one execute task per
accepted ProcessOrder goal and the MultiThreadedExecutor runs those tasks
on separate threads, so a manual 'ros2 action send_goal' accepted while
MenuOS was still executing an order drove the SAME arm from TWO pipelines
(field, 2026-12-17 session 2: DS fault E_ARM_NOT_CLEAR, 'move_group did
not accept the goal in time' -> E_GRASP_FAILED with the cup stranded in
the bay, then the next order's bay place colliding with that leftover cup
-> error_code=99999). Extra goals are now aborted immediately with
E_ARM_BUSY. The bay-occupancy flag survives an abort (leftover cup keeps
the bay blocked, E_BAY_BLOCKED, /robot/clear_bay resets it), the serve
slot is reserved at order start (E_SERVE_FULL before anything is poured)
and every motion waits for joint rest before planning, so the post-transit
start-state deviations that aborted PLACE_SERVE with error_code=-4 cannot
occur (plus a -4 retry and allowed_start_tolerance 0.01 -> 0.03 rad).

v18: the 2026-12-18 field round served four of six orders end to end
(PLACE_SERVE passed every time) but two healthy orders still aborted with
'joint goal failed: error_code=-2' (INVALID_MOTION_PLAN) at RETURN_HOME
and at DISPENSE -- OMPL sampled a colliding elbow swing once and gave up.
The motion executor now retries those transient planning/execution
codes (-1/-2/-4/99999) up to three attempts with a settle wait between
tries. MenuOS additionally reports the FAILING stage (not the last
streamed one) on /menuos/order_status and returns a deterministic 1-based
queue rank from /menuos/create_order.
"""

import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from drinkbot_msgs.action import DispenseIngredient, ProcessOrder
from drinkbot_msgs.msg import ArmStatus, IngredientResult
from drinkbot_msgs.srv import (
    ClearBay,
    DispenseAuthorize,
    GraspAttach,
    GraspDetach,
    SetSafetyStop,
    VerifyJar,
)
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Point, Pose, Quaternion
from std_msgs.msg import Bool, String

from drinkbot_arm.motion_executor import MotionError, MotionExecutor
from drinkbot_ds.states import ArmState, DsFault

# Tool-down orientation for all station poses (tool0 +z points down).
TOOL_DOWN = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)

# Fixed stack-up (v8 gripper geometry, see drinkbot.urdf.xacro):
#   * tool0 is flush with the gripper body's bottom face -- in the
#     gripper_base frame tool0 sits at TOOL0_LOCAL_Z on the workpiece
#     side, so body box and wrist links always stay ABOVE the tool0
#     plane when the tool points down;
#   * tool0 hovers GRASP_OFFSET above the cup centre at grasp, i.e. cup
#     top + 0.025 m (the link6 flange reaches 0.020 m above tool0, plus
#     a 5 mm clearance), and the 0.10 m fingers straddle the cup side;
#   * the grasped cup centre is attached to gripper_base_link at
#     z = TOOL0_LOCAL_Z + grasp_offset (gripper_base +z points at the
#     workpiece, so the offset is positive).
TOOL0_LOCAL_Z = 0.03
GRASP_OFFSET_DEFAULT = 0.075

# Physics-side grasp (v12): the drinkbot_gazebo_grasp world plugin creates
# a Gazebo fixed joint between these entities while the cup is carried.
# Without it the MoveIt attached-body is only a planning-scene proxy and
# the physical cup stays on the counter when the arm lifts.
GRASP_ROBOT_MODEL = "drinkbot"
GRASP_ROBOT_LINK = "gripper_base_link"
GRASP_OBJECT_LINK = "link"
GRASP_SERVICE_TIMEOUT = 3.0

# Rest-surface heights of the cup locations (mirrors station.yaml and
# drinkstation.world -- counter top 0.72 m, bay platform top 0.75 m).
SURFACE_COUNTER = 0.72
SURFACE_BAY = 0.75

CUP_SPAWN = "CUP_SPAWN"
PICK_CUP = "PICK_CUP"
MOVE_TO_BAY = "MOVE_TO_BAY"
PLACE_CUP = "PLACE_CUP"
DISPENSE = "DISPENSE"
PICK_FROM_BAY = "PICK_FROM_BAY"
MOVE_TO_SERVE = "MOVE_TO_SERVE"
PLACE_SERVE = "PLACE_SERVE"
RETURN_HOME = "RETURN_HOME"

STAGE_WEIGHTS = {
    CUP_SPAWN: 0.05,
    PICK_CUP: 0.16,
    MOVE_TO_BAY: 0.28,
    PLACE_CUP: 0.36,
    DISPENSE: 0.85,
    PICK_FROM_BAY: 0.90,
    MOVE_TO_SERVE: 0.95,
    PLACE_SERVE: 0.98,
    RETURN_HOME: 1.00,
}

# Faults the arm may retry once with a fresh authorization.
DISPENSE_RETRYABLE = {
    DsFault.E_PUMP_TIMEOUT,
    DsFault.E_SCALE_NO_PROGRESS,
    DsFault.E_NO_CUP_IN_BAY,
    DsFault.E_ARM_NOT_CLEAR,
}


class OrderAborted(RuntimeError):
    """Raised to unwind the order sequence with fault information."""

    def __init__(self, fault_codes, message):
        super().__init__(message)
        self.fault_codes = list(fault_codes) or ["E_ORDER_ABORTED"]
        self.message = message


def cup_sdf(radius: float, height: float, mass: float) -> str:
    """SDF string for a disposable cup (light, high-friction for grasping)."""
    ixx = mass * (3.0 * radius * radius + height * height) / 12.0
    izz = mass * radius * radius / 2.0
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="__NAME__">
    <link name="link">
      <inertial>
        <mass>{mass:.4f}</mass>
        <inertia><ixx>{ixx:.8f}</ixx><ixy>0</ixy><ixz>0</ixz>
                 <iyy>{ixx:.8f}</iyy><iyz>0</iyz><izz>{izz:.8f}</izz></inertia>
      </inertial>
      <collision name="collision">
        <geometry><cylinder><radius>{radius:.4f}</radius><length>{height:.4f}</length></cylinder></geometry>
        <surface>
          <friction><ode><mu>80.0</mu><mu2>80.0</mu2></ode></friction>
          <contact><ode><min_depth>0.0005</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="visual">
        <geometry><cylinder><radius>{radius:.4f}</radius><length>{height:.4f}</length></cylinder></geometry>
        <material><ambient>0.85 0.85 0.88 1</ambient><diffuse>0.85 0.85 0.88 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
"""


class ArmSystem(Node):

    def __init__(self):
        super().__init__("arm_system")

        # ---------------- parameters ----------------
        self.declare_parameter("planning_frame", "world")
        self.declare_parameter("tool_frame", "tool0")
        self.declare_parameter("auto_spawn_cup", True)
        self.declare_parameter("gripper_open_m", 0.020)
        self.declare_parameter("gripper_closed_m", 0.0115)
        self.declare_parameter("cup_radius_m", 0.030)
        self.declare_parameter("cup_height_m", 0.10)
        self.declare_parameter("cup_mass_kg", 0.05)
        self.declare_parameter("grasp_offset_m", GRASP_OFFSET_DEFAULT)
        self.declare_parameter("vel_scaling", 0.35)
        self.declare_parameter("approach_vel_scaling", 0.15)
        self.declare_parameter("accel_scaling", 0.35)
        self.declare_parameter("pick_retries", 2)
        self.declare_parameter("dispense_retries", 1)

        self.declare_parameter("poses.cup_pick.x", -0.42)
        self.declare_parameter("poses.cup_pick.y", 0.18)
        self.declare_parameter("poses.cup_pick.z_grasp", 0.845)
        self.declare_parameter("poses.cup_pick.z_hover", 1.02)
        self.declare_parameter("poses.dispense_bay.x", 0.30)
        self.declare_parameter("poses.dispense_bay.y", -0.30)
        self.declare_parameter("poses.dispense_bay.z_grasp", 0.878)
        self.declare_parameter("poses.dispense_bay.z_hover", 0.97)
        self.declare_parameter("poses.serving_tray.x", 0.10)
        self.declare_parameter("poses.serving_tray.y", 0.42)
        self.declare_parameter("poses.serving_tray.z_grasp", 0.868)
        self.declare_parameter("poses.serving_tray.z_hover", 1.03)
        # v16 serving-tray place slots, flat world [x0, y0, x1, y1, ...].
        # Cups are 60 mm wide; the tray plate spans x [-0.01, 0.21],
        # y [0.33, 0.51], so these two slots leave 30 mm to the plate edges
        # and a 40 mm wall gap between neighbouring cups -- the carried-cup
        # proxy must never touch an already-served drink.
        self.declare_parameter("serving_tray_slots", [0.05, 0.42, 0.15, 0.42])

        self.declare_parameter("collision_object_names", ["counter"])
        self.declare_parameter("collision_object_types", ["box"])
        self.declare_parameter("collision_object_xyz", [0.0, 0.0, 0.36])
        self.declare_parameter("collision_object_radius", [0.0])
        self.declare_parameter("collision_object_height", [0.0])
        self.declare_parameter("collision_object_size", [1.30, 1.00, 0.72])

        self._frame = str(self.get_parameter("planning_frame").value)
        self._tool = str(self.get_parameter("tool_frame").value)
        self._auto_spawn = bool(self.get_parameter("auto_spawn_cup").value)
        self._grip_open = float(self.get_parameter("gripper_open_m").value)
        self._grip_closed = float(self.get_parameter("gripper_closed_m").value)
        self._cup_r = float(self.get_parameter("cup_radius_m").value)
        self._cup_h = float(self.get_parameter("cup_height_m").value)
        self._cup_m = float(self.get_parameter("cup_mass_kg").value)
        self._grasp_offset = float(self.get_parameter("grasp_offset_m").value)
        self._vel = float(self.get_parameter("vel_scaling").value)
        self._vel_approach = float(self.get_parameter("approach_vel_scaling").value)
        self._acc = float(self.get_parameter("accel_scaling").value)
        self._pick_retries = int(self.get_parameter("pick_retries").value)
        self._dispense_retries = int(self.get_parameter("dispense_retries").value)

        def pose(name):
            p = f"poses.{name}"
            return {
                "x": float(self.get_parameter(f"{p}.x").value),
                "y": float(self.get_parameter(f"{p}.y").value),
                "z_grasp": float(self.get_parameter(f"{p}.z_grasp").value),
                "z_hover": float(self.get_parameter(f"{p}.z_hover").value),
            }

        self._pick_pose = pose("cup_pick")
        self._bay_pose = pose("dispense_bay")
        self._serve_pose = pose("serving_tray")

        raw_slots = list(self.get_parameter("serving_tray_slots").value)
        if len(raw_slots) < 2 or len(raw_slots) % 2:
            raise ValueError(
                "serving_tray_slots must be a flat [x0, y0, x1, y1, ...] list")
        self._serve_slots = [(float(raw_slots[i]), float(raw_slots[i + 1]))
                             for i in range(0, len(raw_slots), 2)]

        # ---------------- state ----------------
        self._lock = threading.RLock()
        self._serve_used = set()          # slot indices occupied by drinks
        self._serve_pending_slot = None   # reserved, cup not yet placed
        self._serve_pending_order = ""
        self._active_order = None         # v17 single-flight guard
        self.state = ArmState.IDLE
        self.order_id = ""
        self.stage = ""
        self.message = "idle"
        self.safety_stop = False
        self.cup_in_bay = False
        self.cup_model = ""
        self._attached_model = None

        # ---------------- ROS interfaces ----------------
        self._latched_qos = QoSProfile(depth=1,
                                       durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self._action_group = MutuallyExclusiveCallbackGroup()
        self._io_group = ReentrantCallbackGroup()

        self.motion = MotionExecutor(self, arm_group="arm",
                                     tool_link=self._tool, planning_frame=self._frame)

        # Build the static station planning scene in the background (req. 8):
        # geometry comes from station.yaml via sim.launch.py parameters.
        threading.Thread(target=self._build_station_scene, daemon=True).start()

        self._order_server = ActionServer(
            self, ProcessOrder, "robot/process_order",
            execute_callback=self._on_process_order,
            callback_group=self._action_group)

        self.create_service(SetSafetyStop, "safety/stop", self._on_safety_stop,
                            callback_group=self._io_group)

        # v17: operator recovery for E_BAY_BLOCKED (see _on_clear_bay).
        self.create_service(ClearBay, "robot/clear_bay", self._on_clear_bay,
                            callback_group=self._io_group)

        self._status_pub = self.create_publisher(ArmStatus, "arm_status", 10)
        self.create_timer(0.5, self._publish_status, callback_group=self._io_group)

        self._bay_cup_pub = self.create_publisher(String, "station/bay_cup",
                                                  self._latched_qos)
        self._safety_pub = self.create_publisher(Bool, "safety/stop_state",
                                                 self._latched_qos)

        self._spawn_client = self.create_client(SpawnEntity, "spawn_entity",
                                                callback_group=self._io_group)
        self._auth_client = self.create_client(DispenseAuthorize, "ds/authorize",
                                               callback_group=self._io_group)
        self._verify_client = self.create_client(VerifyJar, "ds/verify_jar",
                                                 callback_group=self._io_group)
        self._dispense_client = ActionClient(
            self, DispenseIngredient, "ds/dispense", callback_group=self._io_group)
        self._grasp_attach_client = self.create_client(
            GraspAttach, "grasp/attach", callback_group=self._io_group)
        self._grasp_detach_client = self.create_client(
            GraspDetach, "grasp/detach", callback_group=self._io_group)
        self._grasp_plugin_warned = False

        self.get_logger().info("Arm system ready (MoveIt 2 + DS clients up)")

    # ------------------------------------------------------------------
    # status / small helpers
    # ------------------------------------------------------------------

    def _publish_status(self):
        msg = ArmStatus()
        with self._lock:
            msg.state = self.state
            msg.order_id = self.order_id
            msg.stage = self.stage
            msg.message = self.message
            msg.safety_stop = self.safety_stop
            msg.cup_in_bay = self.cup_in_bay
            msg.cup_model = self.cup_model
        self._status_pub.publish(msg)

    def _set_stage(self, stage, message, order_id):
        with self._lock:
            self.state = ArmState.EXECUTING
            self.stage = stage
            self.message = message
            self.order_id = order_id
        self.get_logger().info(f"[{order_id}] {stage}: {message}")

    def _set_idle(self, message="idle"):
        with self._lock:
            self.state = ArmState.IDLE
            self.stage = ""
            self.message = message
            self.order_id = ""

    def _set_fault(self, message, order_id):
        with self._lock:
            self.state = ArmState.FAULT
            self.stage = ""
            self.message = message
            self.order_id = order_id

    def _set_bay_cup(self, model: str):
        with self._lock:
            self.cup_in_bay = bool(model)
            self.cup_model = model
        msg = String()
        msg.data = model
        self._bay_cup_pub.publish(msg)

    @staticmethod
    def _feedback(stage, progress, message, dispensed):
        fb = ProcessOrder.Feedback()
        fb.stage = stage
        fb.progress = float(progress)
        fb.message = message
        fb.dispensed = list(dispensed)
        return fb

    def _check_cancel(self, goal_handle):
        if goal_handle.is_cancel_requested:
            raise OrderAborted(["E_GOAL_PREEMPTED"], "order cancelled by MenuOS")

    # ------------------------------------------------------------------
    # safety + bay-recovery services (req. 8)
    # ------------------------------------------------------------------

    def _on_safety_stop(self, request, response):
        with self._lock:
            was = self.safety_stop
            self.safety_stop = request.active
        if request.active and not was:
            self.get_logger().error(f"SAFETY STOP engaged: {request.reason}")
            self.motion.cancel_all()
            with self._lock:
                self.state = ArmState.ESTOPPED
                self.stage = ""
                self.message = f"safety stop: {request.reason}"
        elif not request.active and was:
            self.get_logger().warning("safety stop released")
            self._set_idle("safety stop released")
            try:  # best-effort re-home
                self.motion.goto_named("home", vel=0.25, accel=0.25)
            except MotionError as exc:
                self.get_logger().warning(f"re-home after stop failed: {exc}")
        msg = Bool()
        msg.data = request.active
        self._safety_pub.publish(msg)
        response.ok = True
        response.message = "safety stop state applied"
        return response

    def _on_clear_bay(self, request, response):
        """v17 operator recovery after E_BAY_BLOCKED.

        A failed order can strand its cup in the dispensing bay; the bay
        flag then blocks every new order (E_BAY_BLOCKED) instead of letting
        the next cup collide with the leftover. After the operator removes
        the physical cup (Gazebo GUI: right-click the cup -> Delete, or a
        full sim restart), this service clears the arm-side state and the
        leftover planning-scene collision object.
        """
        with self._lock:
            model = self.cup_model if self.cup_in_bay else ""
            busy = self._active_order is not None
        if busy:
            response.ok = False
            response.message = ("order in progress; clear the bay between "
                                "orders, not while one is running")
            return response
        if not model:
            response.ok = True
            response.message = "bay already empty"
            return response
        try:
            self.motion.remove_object(model)
        except MotionError as exc:
            self.get_logger().warning(
                f"clear_bay: planning-scene purge of {model} failed: {exc}")
        self._set_bay_cup("")
        response.ok = True
        response.message = (f"bay cleared ({model} unregistered; remove the "
                            "physical cup in Gazebo too, or restart the sim)")
        self.get_logger().info(f"bay cleared by operator: {model}")
        return response

    # ------------------------------------------------------------------
    # station planning scene (req. 8)
    # ------------------------------------------------------------------

    def _build_station_scene(self):
        """Startup sequence: push the static collision geometry (station.yaml
        flat parallel arrays) into move_group's planning scene, then move the
        arm to the SRDF 'home' parking pose so every order starts planning
        from a sane, collision-free state."""
        if not self.motion.wait_scene_service(120.0):
            self.get_logger().error(
                "apply_planning_scene not reachable; station scene not built")
            return
        names = list(self.get_parameter("collision_object_names").value)
        types = list(self.get_parameter("collision_object_types").value)
        xyz = list(self.get_parameter("collision_object_xyz").value)
        radius = list(self.get_parameter("collision_object_radius").value)
        height = list(self.get_parameter("collision_object_height").value)
        size = list(self.get_parameter("collision_object_size").value)
        objects = []
        for i, name in enumerate(names):
            objects.append({
                "name": name,
                "type": types[i],
                "xyz": xyz[3 * i: 3 * i + 3],
                "radius": radius[i],
                "height": height[i],
                "size": size[3 * i: 3 * i + 3],
            })
        try:
            self.motion.add_static_objects(objects)
            self.get_logger().info(
                f"station planning scene applied ({len(objects)} collision objects)")
        except MotionError as exc:
            self.get_logger().error(f"station planning scene failed: {exc}")

        if self.motion.wait_move_group(120.0):
            try:
                self.motion.goto_named("home", vel=0.25, accel=0.25)
            except MotionError as exc:
                self.get_logger().warning(f"startup home move failed: {exc}")

    # ------------------------------------------------------------------
    # DS interaction (req. 6)
    # ------------------------------------------------------------------

    def _call_service(self, client, request, label, timeout_s=20.0):
        fut = client.call_async(request)
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s):
            raise OrderAborted(["E_DS_UNREACHABLE"],
                               f"DS service {label} did not respond in time")
        return fut.result()

    def _preflight_jars(self, steps):
        """Jar-presence + level verification for every ingredient (req. 6)."""
        for ingredient, grams in steps:
            req = VerifyJar.Request()
            req.ingredient_id = ingredient
            resp = self._call_service(self._verify_client, req, "ds/verify_jar")
            if not resp.ok:
                raise OrderAborted(
                    [resp.fault_code or DsFault.E_JAR_MISSING],
                    f"preflight failed for {ingredient}: {resp.message}")
            self.get_logger().info(
                f"preflight {ingredient}: present={resp.present} "
                f"level={resp.level_g:.1f} g")

    def _dispense_step(self, order_id, seq, ingredient, grams):
        """Authorize + metered dispense with one retry for transient faults."""
        attempt = 0
        while True:
            req = DispenseAuthorize.Request()
            req.order_id = order_id
            req.step_seq = seq
            req.ingredient_id = ingredient
            req.quantity_g = float(grams)
            auth = self._call_service(self._auth_client, req, "ds/authorize")
            if not auth.ok:
                raise OrderAborted(
                    [auth.fault_code or DsFault.E_AUTH_INVALID],
                    f"authorization refused for {ingredient}: {auth.message}")

            goal = DispenseIngredient.Goal()
            goal.token = auth.token
            goal.order_id = order_id
            goal.step_seq = seq
            goal.ingredient_id = ingredient
            goal.quantity_g = float(grams)

            done = threading.Event()
            fut = self._dispense_client.send_goal_async(goal)
            fut.add_done_callback(lambda _f: done.set())
            if not done.wait(10.0):
                raise OrderAborted(["E_DS_UNREACHABLE"],
                                   "DS dispense action unavailable")
            gh = fut.result()
            res_fut = gh.get_result_async()
            done = threading.Event()
            res_fut.add_done_callback(lambda _f: done.set())
            if not done.wait(600.0):
                gh.cancel_goal()
                raise OrderAborted(["E_DS_UNREACHABLE"],
                                   f"DS dispense timed out for {ingredient}")
            result = res_fut.result().result
            if result.success:
                self.get_logger().info(
                    f"DS ack {order_id}#{seq}: {result.dispensed_g:.1f} g of {ingredient}")
                return result.dispensed_g

            fault = result.fault_code or "E_DS_FAULT"
            if fault in DISPENSE_RETRYABLE and attempt < self._dispense_retries:
                attempt += 1
                self.get_logger().warning(
                    f"transient DS fault {fault} for {ingredient} "
                    f"(attempt {attempt}/{self._dispense_retries + 1}): {result.message}")
                time.sleep(1.0)
                continue
            raise OrderAborted([fault], f"dispense failed for {ingredient}: {result.message}")

    # ------------------------------------------------------------------
    # cup handling
    # ------------------------------------------------------------------

    def _warn_grasp_plugin_once(self, detail):
        """Loud one-shot warning: physics grasp is degraded to MoveIt-only."""
        if not self._grasp_plugin_warned:
            self._grasp_plugin_warned = True
            self.get_logger().warning(
                f"physics grasp unavailable ({detail}); the cup will NOT "
                "follow the gripper in Gazebo. Rebuild the workspace "
                "(colcon build) so the drinkbot_gazebo_grasp plugin and the "
                "new drinkbot_msgs services are installed, then relaunch.")
        else:
            self.get_logger().warning(f"physics grasp unavailable: {detail}")

    def _call_grasp_service(self, client, req, label):
        """Async service call with a wall-clock deadline; None on timeout."""
        fut = client.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(GRASP_SERVICE_TIMEOUT):
            return None
        return fut.result()

    def _gazebo_attach(self, order_id, model):
        """Physics-side grasp: fix the cup to gripper_base_link in Gazebo.

        Called BEFORE the fingers close so the joint locks the exact grasp
        pose and the 0.5 mm finger press cannot shove the cup. Degrades to
        a warning if the plugin is missing (MoveIt-only pseudo grasp).
        """
        req = GraspAttach.Request()
        req.model_name = GRASP_ROBOT_MODEL
        req.link_name = GRASP_ROBOT_LINK
        req.object_name = model
        req.object_link = GRASP_OBJECT_LINK
        try:
            if not self._grasp_attach_client.wait_for_service(timeout_sec=1.0):
                self._warn_grasp_plugin_once("/grasp/attach service not found")
                return False
            resp = self._call_grasp_service(
                self._grasp_attach_client, req, "grasp/attach")
            if resp is None:
                self._warn_grasp_plugin_once("/grasp/attach timed out")
                return False
            if not resp.ok:
                self._warn_grasp_plugin_once(f"/grasp/attach refused: {resp.message}")
                return False
            self.get_logger().info(
                f"[{order_id}] physics grasp: {model} fixed to {GRASP_ROBOT_LINK}")
            return True
        except Exception as exc:  # noqa: BLE001 - grasp must never kill the node
            self._warn_grasp_plugin_once(f"/grasp/attach error: {exc}")
            return False

    def _gazebo_detach(self, order_id, model):
        """Physics-side release: remove the gripper<->cup fixed joint."""
        req = GraspDetach.Request()
        req.object_name = model
        try:
            if not self._grasp_detach_client.wait_for_service(timeout_sec=1.0):
                self._warn_grasp_plugin_once("/grasp/detach service not found")
                return False
            resp = self._call_grasp_service(
                self._grasp_detach_client, req, "grasp/detach")
            if resp is None:
                self._warn_grasp_plugin_once("/grasp/detach timed out")
                return False
            if not resp.ok:
                self.get_logger().warning(f"/grasp/detach refused: {resp.message}")
                return False
            self.get_logger().info(f"[{order_id}] physics release: {model} detached")
            return True
        except Exception as exc:  # noqa: BLE001
            self._warn_grasp_plugin_once(f"/grasp/detach error: {exc}")
            return False

    def _spawn_cup(self, order_id) -> str:
        model = f"cup_{order_id}".replace("-", "_")
        sdf = cup_sdf(self._cup_r, self._cup_h, self._cup_m).replace("__NAME__", model)
        req = SpawnEntity.Request()
        req.name = model
        req.xml = sdf
        req.reference_frame = self._frame
        req.initial_pose = Pose()
        req.initial_pose.position.x = self._pick_pose["x"]
        req.initial_pose.position.y = self._pick_pose["y"]
        req.initial_pose.position.z = SURFACE_COUNTER + self._cup_h / 2.0
        req.initial_pose.orientation.w = 1.0

        fut = self._spawn_client.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(20.0):
            raise OrderAborted(["E_CUP_SPAWN_FAILED"], "spawn_entity not responding")
        resp = fut.result()
        if not resp.success:
            raise OrderAborted(["E_CUP_SPAWN_FAILED"], f"spawn failed: {resp.status_message}")

        # Register the cup with the planning scene so the arm plans around /
        # with it.
        self.motion.add_cylinder(model,
                                 (self._pick_pose["x"], self._pick_pose["y"],
                                  SURFACE_COUNTER + self._cup_h / 2.0),
                                 self._cup_r, self._cup_h)
        return model

    def _hop(self, x, y, z, label, vel=None, accel=None):
        """Short vertical move between the hover and the grasp height.

        v15: these hops used to be OMPL free-space goals. For a target
        (almost) equal to the current pose, RRT-Connect samples redundant
        elbow swings whose end states can clip ds_column with the fingers
        ('Computed path is not valid ... ds_column vs left_finger_link' ->
        INVALID_MOTION_PLAN, error_code=-2) -- the flaky PLACE_CUP abort
        seen in the field. A straight-line Cartesian descent keeps the
        ~0.10 m horizontal clearance to the column constant and is verified
        collision-free per 8 mm step by move_group; OMPL stays as the
        fallback if the straight line is refused.
        """
        vel = self._vel if vel is None else vel
        accel = self._acc if accel is None else accel
        try:
            self.motion.goto_pose_straight(
                x, y, z, TOOL_DOWN.x, TOOL_DOWN.y, TOOL_DOWN.z, TOOL_DOWN.w,
                vel=vel, accel=accel)
        except MotionError as exc:
            self.get_logger().warning(
                f"straight-line {label} failed ({exc}); "
                "retrying as free-space goal")
            self.motion.goto_pose(x, y, z, TOOL_DOWN.x, TOOL_DOWN.y,
                                  TOOL_DOWN.z, TOOL_DOWN.w, vel=vel, accel=accel)

    def _pick_cup(self, order_id, model, station=None, surface_z=SURFACE_COUNTER,
                  pre_positioned=False):
        """Hover -> descend -> grip -> attach -> lift (collision-aware).

        ``station`` defaults to the cup supply slot; the bay pick passes
        the dispense-bay pose. ``surface_z`` is the height of the surface
        the cup rests on (counter top 0.72, bay platform top 0.75) and is
        used to restore the planning-scene object after a failed attempt.
        ``pre_positioned`` skips the hover transit when the caller has
        already moved the tool to the hover height (v15: re-issuing that
        same-pose OMPL goal was itself a flaky INVALID_MOTION_PLAN source).
        """
        if station is None:
            station = self._pick_pose
        px, py = station["x"], station["y"]
        z_g, z_h = station["z_grasp"], station["z_hover"]
        attach_z = self._grasp_offset + TOOL0_LOCAL_Z
        last_error = ""

        for attempt in range(1, self._pick_retries + 1):
            attached = False
            # Only the first try of a pre-positioned pick skips the hover
            # transit; after a failed attempt the recovery parks the arm at
            # home, so every retry must re-approach the hover height first.
            from_hover = pre_positioned and attempt == 1
            try:
                self.motion.open_gripper(self._grip_open)
                if not from_hover:
                    self.motion.goto_pose(px, py, z_h, TOOL_DOWN.x, TOOL_DOWN.y,
                                          TOOL_DOWN.z, TOOL_DOWN.w,
                                          vel=self._vel, accel=self._acc)
                self._hop(px, py, z_g, "grasp descent", vel=self._vel_approach)
                # v12 physics grasp BEFORE the fingers close: the gazebo
                # fixed joint locks the cup to gripper_base_link at the
                # exact grasp pose, so the closing fingers cannot shove it
                # and the cup follows every subsequent motion.
                self._gazebo_attach(order_id, model)
                self.motion.close_gripper(self._grip_closed)
                # MoveIt attach semantics: if a world object with the same
                # id still exists, its CURRENT world pose -- not the pose
                # carried in the message -- may become the attached pose.
                # Purge the world copy first so the bottom-trimmed attach
                # pose (>= 20 mm above the rest surface) is applied
                # verbatim; a stale world copy would drag the proxy bottom
                # back onto the counter / bay platform and re-create the
                # colliding-start-state failure on the lift.
                try:
                    self.motion.remove_object(model)
                except MotionError:
                    pass
                self.motion.attach_object(model, self._cup_r, self._cup_h,
                                          attach_z)
                attached = True
                self._hop(px, py, z_h, "grasp lift")
                with self._lock:
                    self._attached_model = model
                self.get_logger().info(f"[{order_id}] cup grasped (attempt {attempt})")
                return
            except MotionError as exc:
                last_error = str(exc)
                self.get_logger().warning(
                    f"[{order_id}] pick attempt {attempt}/{self._pick_retries} "
                    f"failed: {exc}")
                # Ensure we do not carry a phantom object into the next try:
                # detach only if the grasp actually attached (detaching a
                # never-attached body makes move_group log "Attached body
                # ... not found"), then always re-register the cup as a
                # free world object at its rest pose.
                if attached:
                    try:
                        self.motion.detach_only(model)
                    except MotionError:
                        pass
                # Release the physics joint too -- the cup drops back onto
                # its rest surface for the next attempt.
                self._gazebo_detach(order_id, model)
                try:
                    self.motion.add_cylinder(
                        model, (px, py, surface_z + self._cup_h / 2.0),
                        self._cup_r, self._cup_h)
                except MotionError:
                    pass
                try:
                    self.motion.open_gripper(self._grip_open)
                except MotionError:
                    pass
                try:
                    self.motion.goto_named("home", vel=0.3, accel=0.3)
                except MotionError:
                    pass
        raise OrderAborted(["E_GRASP_FAILED"],
                           f"could not grasp cup after {self._pick_retries} "
                           f"attempts: {last_error}")

    def _place_cup(self, order_id, model, station):
        """Descend -> release -> detach (cup becomes a free world object).

        v15: the caller has already moved to the hover height, so this no
        longer re-issues that same-pose OMPL goal -- planning a
        zero-length move was exactly the flaky INVALID_MOTION_PLAN
        (error_code=-2) abort at PLACE_CUP. The descent and the retract
        are straight-line Cartesian hops with OMPL fallback.
        """
        sx, sy = station["x"], station["y"]
        z_g, z_h = station["z_grasp"], station["z_hover"]
        cup_center_z = z_g - self._grasp_offset
        self._hop(sx, sy, z_g, "place descent", vel=self._vel_approach)
        # v12: release the physics joint while the pads still hold the cup
        # at the place pose, then retract the fingers (retracting only ever
        # REDUCES the 0.5 mm penetration, so no contact force can shove it).
        self._gazebo_detach(order_id, model)
        self.motion.open_gripper(self._grip_open)
        self.motion.detach_object(model, (sx, sy, cup_center_z),
                                  self._cup_r, self._cup_h)
        with self._lock:
            self._attached_model = None
        self._hop(sx, sy, z_h, "place retract")

    # ------------------------------------------------------------------
    # serving-tray slot management (v16)
    # ------------------------------------------------------------------

    def _serve_slot_station(self, idx):
        """Station dict for serving-tray slot ``idx`` (tray z, slot x/y)."""
        sx, sy = self._serve_slots[idx]
        return {"x": sx, "y": sy,
                "z_grasp": self._serve_pose["z_grasp"],
                "z_hover": self._serve_pose["z_hover"]}

    def _reserve_serve_slot(self, order_id):
        """Reserve the lowest free serving-tray slot, fail fast if full.

        Called at ORDER START (v17, right after preflight) so a full tray
        aborts with E_SERVE_FULL before a single cup is spawned or a single
        drop is poured. No concurrency to worry about: orders are serialized
        by the v17 single-flight guard, so no other order can steal the slot
        between reserve and place.
        """
        with self._lock:
            free = [i for i in range(len(self._serve_slots))
                    if i not in self._serve_used]
            if not free:
                raise OrderAborted(
                    ["E_SERVE_FULL"],
                    "serving tray is full: remove finished drinks (restart "
                    "the simulation or clear the tray) and re-submit")
            idx = free[0]
            self._serve_used.add(idx)
            self._serve_pending_slot = idx
            self._serve_pending_order = order_id
        sx, sy = self._serve_slots[idx]
        self.get_logger().info(
            f"[{order_id}] serve slot {idx} reserved at ({sx:.3f}, {sy:.3f})")
        return idx

    def _confirm_serve_slot(self, idx, order_id):
        """Mark a reserved slot as finally occupied (cup is on the tray)."""
        with self._lock:
            self._serve_used.add(idx)
            if self._serve_pending_slot == idx:
                self._serve_pending_slot = None
                self._serve_pending_order = ""
        self.get_logger().info(
            f"[{order_id}] drink left in serve slot {idx} "
            f"({len(self._serve_used)}/{len(self._serve_slots)} occupied)")

    def _release_serve_slot_if_unplaced(self, order_id):
        """Abort path: free the reservation unless the cup may sit there.

        If the abort happened while moving to / descending on the tray the
        cleanup drops the cup roughly onto the reserved slot, so that slot
        stays used; for earlier aborts (bay, dispense) the cup never left
        the bay and the slot is returned to the free pool.
        """
        with self._lock:
            idx = self._serve_pending_slot
            if idx is None or self._serve_pending_order != order_id:
                return
            self._serve_pending_slot = None
            self._serve_pending_order = ""
            if self.stage in (MOVE_TO_SERVE, PLACE_SERVE):
                self.get_logger().warning(
                    f"[{order_id}] serve slot {idx} kept occupied "
                    "(cup may have been dropped there)")
            else:
                self._serve_used.discard(idx)
                self.get_logger().info(
                    f"[{order_id}] serve slot {idx} released (order "
                    "aborted before serving)")

    def _cleanup_after_abort(self, order_id):
        """Best-effort recovery so the station stays usable (req. 8)."""
        with self._lock:
            model = self._attached_model
            self._attached_model = None
            bay_model = self.cup_model if self.cup_in_bay else ""
        if model:
            # Physics first: drop the cup where the arm currently stands.
            self._gazebo_detach("cleanup", model)
            try:
                self.motion.detach_only(model)
            except MotionError:
                pass
            # MoveIt 2 Humble re-adds the detached body to the collision
            # world at its current global pose (PlanningScene::detachObject
            # -> world_->addToObject), i.e. hanging below the gripper where
            # ever the abort happened. Purge that world copy so the recovery
            # moves (open + home) are not blocked by a phantom cup touching
            # the fingers -- the physical cup stays where Gazebo left it.
            try:
                self.motion.remove_object(model)
            except MotionError:
                pass
        try:
            self.motion.open_gripper(self._grip_open)
        except MotionError:
            pass
        try:
            self.motion.goto_named("home", vel=0.25, accel=0.25)
        except MotionError:
            pass
        # v17: keep bay occupancy truthful. The flag is cleared only when a
        # pick actually removed the cup from the bay (PICK_FROM_BAY), so an
        # aborted order's stranded cup keeps it set and the bay stays
        # blocked (E_BAY_BLOCKED) instead of the NEXT order silently trying
        # to place its cup on top of the leftover (field, 2026-12-17
        # session 2: fraction=0.15 descent -> error_code=99999). The only
        # case that frees the bay during cleanup is the carried cup being
        # the bay cup -- the flag is already cleared in that path, so this
        # is just a defensive no-op.
        if model and model == bay_model:
            self._set_bay_cup("")

    # ------------------------------------------------------------------
    # order action server (req. 3 + req. 7 coordination)
    # ------------------------------------------------------------------

    def _on_process_order(self, goal_handle) -> ProcessOrder.Result:
        """v17 single-flight guard around the order pipeline.

        rclpy runs one execute task per accepted goal on its own executor
        thread, so two accepted goals ran CONCURRENTLY (field evidence:
        ORD-000001's DISPENSE and ORD-TEST1's PICK_CUP interleaved, the DS
        faulted E_ARM_NOT_CLEAR because both orders overwrote the shared
        stage field, and move_group serialized the mixed trajectories into
        timeouts and planning failures). MenuOS itself is safe -- its FIFO
        worker sends one goal at a time -- but nothing stopped a MANUAL
        'ros2 action send_goal' from being accepted mid-order. Extra goals
        are now aborted immediately with E_ARM_BUSY and a self-explanatory
        message; retry once the current order finished.
        """
        goal = goal_handle.request
        order_id = goal.order_id or "ORD-UNKNOWN"

        with self._lock:
            if self.safety_stop:
                result = ProcessOrder.Result()
                result.success = False
                result.message = "safety stop engaged, refusing new orders"
                result.fault_codes = ["E_SAFETY_STOP"]
                result.stage_reached = ""
                goal_handle.abort()
                return result
            if self._active_order is not None:
                result = ProcessOrder.Result()
                result.success = False
                result.message = (f"arm is busy with order '{self._active_order}'; "
                                  "orders run one at a time - wait for it to "
                                  "finish, then send this one again")
                result.fault_codes = ["E_ARM_BUSY"]
                result.stage_reached = ""
                goal_handle.abort()
                self.get_logger().error(
                    f"[{order_id}] refused (E_ARM_BUSY): {result.message}")
                return result
            self._active_order = order_id

        try:
            return self._execute_order(goal_handle)
        finally:
            with self._lock:
                self._active_order = None

    def _execute_order(self, goal_handle) -> ProcessOrder.Result:
        goal = goal_handle.request
        order_id = goal.order_id or "ORD-UNKNOWN"
        result = ProcessOrder.Result()
        dispensed = []

        with self._lock:
            if self.safety_stop:
                result.success = False
                result.message = "safety stop engaged, refusing new orders"
                result.fault_codes = ["E_SAFETY_STOP"]
                result.stage_reached = ""
                goal_handle.abort()
                return result

        self._set_stage(CUP_SPAWN, "order accepted", order_id)

        try:
            steps = []
            for raw in goal.steps:
                name, sep, grams = raw.partition(":")
                if not sep:
                    raise OrderAborted(["E_BAD_STEPS"],
                                       f"malformed step {raw!r} (want 'ingredient:grams')")
                steps.append((name.strip(), float(grams)))
            if not steps:
                raise OrderAborted(["E_BAD_STEPS"], "order has no ingredient steps")
            self.get_logger().info(
                f"[{order_id}] recipe {goal.recipe_id} x{goal.size_scale}: "
                + ", ".join(f"{n}:{g:.1f}g" for n, g in steps))

            # v17: a leftover cup from a previously aborted order physically
            # blocks the bay -- placing a new cup on top of it produced the
            # fraction=0.15 descent and OMPL 'Unable to sample any valid
            # states' (error_code=99999) seen in the field. Fail fast with
            # an operator action instead of a cryptic planner error.
            with self._lock:
                bay_model = self.cup_model if self.cup_in_bay else ""
            if bay_model:
                raise OrderAborted(
                    ["E_BAY_BLOCKED"],
                    f"dispensing bay still holds cup '{bay_model}' from a "
                    "previous failed order; delete that cup in Gazebo "
                    "(right-click -> Delete) and call 'ros2 service call "
                    "/robot/clear_bay drinkbot_msgs/srv/ClearBay \"{}\"', "
                    "or restart the simulation")

            # Preflight the DS jars before touching anything physical.
            self._preflight_jars(steps)

            # v16/v17: reserve the serve slot BEFORE anything is moved or
            # poured -- a full tray now aborts with E_SERVE_FULL at order
            # start instead of wasting a finished drink (the 2026-12-17 log
            # showed ORD-000002 fully dispensed, THEN E_SERVE_FULL).
            # Orders are serialized (single-flight guard), so the slot
            # cannot be stolen between reserve and place.
            slot_idx = self._reserve_serve_slot(order_id)
            serve_station = self._serve_slot_station(slot_idx)

            # 1) cup supply
            self._check_cancel(goal_handle)
            if self._auto_spawn:
                model = self._spawn_cup(order_id)
            else:
                model = f"cup_{order_id}".replace("-", "_")
            goal_handle.publish_feedback(self._feedback(
                CUP_SPAWN, STAGE_WEIGHTS[CUP_SPAWN], "cup ready", dispensed))

            # 2) pick cup from the supply slot
            self._set_stage(PICK_CUP, "approaching cup dispenser", order_id)
            self._check_cancel(goal_handle)
            self._pick_cup(order_id, model)
            goal_handle.publish_feedback(self._feedback(
                PICK_CUP, STAGE_WEIGHTS[PICK_CUP], "cup grasped", dispensed))

            # 3) place cup in the DS dispensing bay
            self._set_stage(MOVE_TO_BAY, "moving cup to dispensing bay", order_id)
            self._check_cancel(goal_handle)
            self.motion.goto_pose(self._bay_pose["x"], self._bay_pose["y"],
                                  self._bay_pose["z_hover"], TOOL_DOWN.x, TOOL_DOWN.y,
                                  TOOL_DOWN.z, TOOL_DOWN.w, vel=self._vel, accel=self._acc)
            goal_handle.publish_feedback(self._feedback(
                MOVE_TO_BAY, STAGE_WEIGHTS[MOVE_TO_BAY], "over bay", dispensed))

            self._set_stage(PLACE_CUP, "releasing cup in bay", order_id)
            self._check_cancel(goal_handle)
            try:
                self._place_cup(order_id, model, self._bay_pose)
            except MotionError as exc:
                # v16: a bay place planning failure is a diagnosable fault,
                # not "unexpected" -- surface it with its own fault code.
                raise OrderAborted(["E_PLACE_FAILED"],
                                   f"bay place failed: {exc}") from exc
            self._set_bay_cup(model)
            goal_handle.publish_feedback(self._feedback(
                PLACE_CUP, STAGE_WEIGHTS[PLACE_CUP], "cup seated in bay", dispensed))

            # 4) dispense every recipe step (arm parked in watch pose)
            self._set_stage(DISPENSE, "parking in dispense watch pose", order_id)
            self._check_cancel(goal_handle)
            self.motion.goto_named("watch", vel=self._vel, accel=self._acc)

            base = STAGE_WEIGHTS[PLACE_CUP]
            span = STAGE_WEIGHTS[DISPENSE] - base
            for idx, (ingredient, grams) in enumerate(steps):
                self._check_cancel(goal_handle)
                local = f"dispensing {ingredient} {grams:.1f} g"
                self._set_stage(DISPENSE, f"step {idx}: {local}", order_id)

                got = self._dispense_step(order_id, idx, ingredient, grams)
                dispensed.append(IngredientResult(
                    ingredient_id=ingredient,
                    requested_g=float(grams),
                    dispensed_g=float(got)))
                progress = base + span * (idx + 1) / len(steps)
                goal_handle.publish_feedback(self._feedback(
                    DISPENSE, progress, f"step {idx}: {ingredient} done", dispensed))

            # 5) retrieve the finished drink. The serve slot was reserved
            # at order start (before the cup was even spawned), so a tray
            # problem can never surface this late anymore.
            serve_station = self._serve_slot_station(slot_idx)

            self._set_stage(PICK_FROM_BAY, "picking cup from bay", order_id)
            self._check_cancel(goal_handle)
            self.motion.goto_pose(self._bay_pose["x"], self._bay_pose["y"],
                                  self._bay_pose["z_hover"], TOOL_DOWN.x, TOOL_DOWN.y,
                                  TOOL_DOWN.z, TOOL_DOWN.w, vel=self._vel, accel=self._acc)
            self._pick_cup(order_id, model,
                           station=self._bay_pose, surface_z=SURFACE_BAY,
                           pre_positioned=True)
            self._set_bay_cup("")
            goal_handle.publish_feedback(self._feedback(
                PICK_FROM_BAY, STAGE_WEIGHTS[PICK_FROM_BAY], "cup retrieved", dispensed))

            # 6) serve into the reserved slot (v16: the slot, not the tray
            # centre -- a previous drink's world collision object occupies
            # whatever slot it was served into, and descending onto it made
            # the v15 second order fail with fraction=0.45 / error 99999)
            self._set_stage(
                MOVE_TO_SERVE,
                f"moving drink to serving area (slot {slot_idx})", order_id)
            self._check_cancel(goal_handle)
            self.motion.goto_pose(serve_station["x"], serve_station["y"],
                                  serve_station["z_hover"], TOOL_DOWN.x, TOOL_DOWN.y,
                                  TOOL_DOWN.z, TOOL_DOWN.w, vel=self._vel, accel=self._acc)
            goal_handle.publish_feedback(self._feedback(
                MOVE_TO_SERVE, STAGE_WEIGHTS[MOVE_TO_SERVE],
                f"over serving tray slot {slot_idx}", dispensed))

            self._set_stage(PLACE_SERVE,
                            f"placing drink in slot {slot_idx}", order_id)
            self._check_cancel(goal_handle)
            try:
                self._place_cup(order_id, model, serve_station)
            except MotionError as exc:
                raise OrderAborted(["E_PLACE_FAILED"],
                                   f"serve place failed: {exc}") from exc
            self._confirm_serve_slot(slot_idx, order_id)
            goal_handle.publish_feedback(self._feedback(
                PLACE_SERVE, STAGE_WEIGHTS[PLACE_SERVE],
                f"drink served (slot {slot_idx})", dispensed))

            # 7) park
            self._set_stage(RETURN_HOME, "returning home", order_id)
            self.motion.goto_named("home", vel=self._vel, accel=self._acc)
            goal_handle.publish_feedback(self._feedback(
                RETURN_HOME, 1.0, "order complete", dispensed))

            result.success = True
            result.message = f"order {order_id} served"
            result.stage_reached = RETURN_HOME
            result.dispensed = dispensed
            result.fault_codes = []
            goal_handle.succeed()
            self._set_idle(f"{order_id} served")
            return result

        except OrderAborted as exc:
            self.get_logger().error(f"[{order_id}] aborted: {exc.fault_codes}: {exc.message}")
            self._release_serve_slot_if_unplaced(order_id)
            self._cleanup_after_abort(order_id)
            result.success = False
            result.message = exc.message
            result.stage_reached = self.stage
            result.dispensed = dispensed
            result.fault_codes = exc.fault_codes
            goal_handle.abort()
            self._set_fault(exc.message, order_id)
            return result
        except Exception as exc:  # noqa: BLE001 -- last-resort guard
            self.get_logger().error(f"[{order_id}] unexpected failure: {exc}")
            self._release_serve_slot_if_unplaced(order_id)
            self._cleanup_after_abort(order_id)
            result.success = False
            result.message = str(exc)
            result.stage_reached = self.stage
            result.dispensed = dispensed
            result.fault_codes = ["E_INTERNAL"]
            goal_handle.abort()
            self._set_fault(str(exc), order_id)
            return result


def main(args=None):
    rclpy.init(args=args)
    node = ArmSystem()
    executor = MultiThreadedExecutor(num_threads=10)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
