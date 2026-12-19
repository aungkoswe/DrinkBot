#!/usr/bin/env python3
"""Thin, dependency-light client layer over MoveIt 2 for the DrinkBot arm.

Instead of moveit_commander (legacy) this module speaks to move_group
directly:

* ``moveit_msgs/action/MoveGroup`` on ``/move_action`` for arm motions
  (Cartesian pose goals, joint goals, named SRDF states);
* ``moveit_msgs/srv/GetCartesianPath`` on ``/compute_cartesian_path`` plus
  ``moveit_msgs/action/ExecuteTrajectory`` on ``/execute_trajectory`` for
  straight-line moves (v15: the hover <-> grasp hops, where free-space
  OMPL goals were flaky);
* ``control_msgs/action/FollowJointTrajectory`` on
  ``gripper_controller/follow_joint_trajectory`` for the parallel gripper;
* ``moveit_msgs/srv/ApplyPlanningScene`` on ``apply_planning_scene`` for
  collision objects, attach/detach of the cup and station geometry.

All calls are blocking and safe to use from a MultiThreadedExecutor
worker thread (goal futures are waited on with ``threading.Event``).
"""

import threading
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    OrientationConstraint,
    PlanningOptions,
    PlanningScene,
    PositionConstraint,
    RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class MotionError(RuntimeError):
    pass


# Bottom clearance between the attached-cup collision proxy and the rest
# surface (counter top 0.72 m, bay platform 0.75 m, serving tray 0.74 m).
#
# The cup proxy used to be attached with its FULL height, i.e. its bottom
# reached exactly down to the surface the cup rests on. The pose goal
# tolerates +-10 mm (constraint sphere 0.01 m) and the trajectory settles
# within a few mm, so at attach time the proxy bottom could sit a few mm
# BELOW the surface top. move_group then reported the start state in
# collision ('counter'/'bay_platform' vs attached cup), FixStartStateCollision
# planned from a jiggled state but PREPENDS the original colliding state at
# path index 0, so path validation always failed again -> every lift was
# rejected with INVALID_MOTION_PLAN (error_code=-2) and the pick aborted
# with E_GRASP_FAILED (seen at PICK_CUP attempt 1 and, worst, on BOTH
# attempts of PICK_FROM_BAY in the v10 run).
#
# Keeping the proxy TOP fixed (where the fingers hold the cup) and lifting
# only its bottom gives a deterministic >= 20 mm clearance to the rest
# surface, independent of where the arm actually stops.
ATTACH_BOTTOM_CLEARANCE_M = 0.02

# v17 start-state settle handling. move_group validates every trajectory
# against the LIVE joint state before executing it (allowed_start_tolerance,
# see moveit_controllers.yaml -- raised 0.01 -> 0.03 rad in v17). In the
# 2026-12-17 field log the serve descent was computed 9 ms after the
# MOVE_TO_SERVE transit reported success and got rejected twice:
#
#   Invalid Trajectory: start point deviates from current robot state more
#   than 0.01 joint 'elbow_pitch_joint': expected: -1.59532, current: -1.56971
#
# ... surfacing as CONTROL_FAILED (error_code=-4) at PLACE_SERVE. The arm
# was still micro-settling (physics oscillation after the transit) when the
# next trajectory was validated. wait_for_settle() waits for joint rest
# before planning; the -4 retry below is the second net if residual motion
# slips past the wait.
SETTLE_TOL_RAD = 0.003      # max joint drift over the window to count as rest
SETTLE_WINDOW_S = 0.20      # observation window between two joint snapshots
SETTLE_MAX_WAIT_S = 1.5     # never block longer than this (then proceed)


def _attach_proxy_geometry(height: float, z_rel_gripper: float,
                           clearance: float):
    """Trim an attached-object cylinder so its bottom clears the rest surface.

    The gripper_base +z axis points at the workpiece, so the proxy TOP is
    at ``z_rel_gripper - height / 2`` (closest to the base) and the BOTTOM
    at ``z_rel_gripper + height / 2`` (touching the rest surface). Keeping
    the top fixed and raising the bottom by ``clearance`` gives:

        height_eff = height - clearance
        z_rel_eff  = z_rel_gripper - clearance / 2

    ``clearance`` is clamped to half the height so the proxy never
    degenerates for small objects.
    """
    clearance = min(max(float(clearance), 0.0), 0.5 * float(height))
    height_eff = float(height) - clearance
    z_rel_eff = float(z_rel_gripper) - clearance / 2.0
    return height_eff, z_rel_eff


def _duration_msg(seconds: float) -> Duration:
    """Convert seconds to a builtin_interfaces/Duration message.

    In rclpy ``JointTrajectoryPoint.time_from_start`` must be a Duration
    sub-message; assigning a bare float raises AssertionError.
    """
    seconds = float(seconds)
    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return Duration(sec=sec, nanosec=nanosec)


class MotionExecutor:
    """Blocking motion + planning-scene API used by the order sequencer."""

    PLANNING_TIMEOUT_S = 10.0

    # Joint-space parking poses, copied from drinkbot.srdf group_states.
    # move_group does NOT resolve a Constraints message that only carries a
    # *name* in a MoveGroup action goal (that is a client-side feature of
    # move_group_interface), so named targets are resolved here. Keep in
    # sync with the SRDF!
    NAMED_STATES = {
        "arm": {
            "home": {
                "shoulder_pan_joint": 0.0, "shoulder_pitch_joint": 0.55,
                "elbow_pitch_joint": -1.35, "forearm_roll_joint": 0.0,
                "wrist_pitch_joint": 0.80, "wrist_roll_joint": 0.0,
            },
            "watch": {
                "shoulder_pan_joint": 0.55, "shoulder_pitch_joint": 0.15,
                "elbow_pitch_joint": -1.40, "forearm_roll_joint": 0.0,
                "wrist_pitch_joint": 1.25, "wrist_roll_joint": 0.0,
            },
            "stow": {
                "shoulder_pan_joint": 0.0, "shoulder_pitch_joint": 0.05,
                "elbow_pitch_joint": -0.15, "forearm_roll_joint": 0.0,
                "wrist_pitch_joint": 0.10, "wrist_roll_joint": 0.0,
            },
        },
    }

    def __init__(self, node: Node, arm_group: str = "arm",
                 tool_link: str = "tool0", planning_frame: str = "world"):
        self._node = node
        self._arm_group = arm_group
        self._tool_link = tool_link
        self._frame = planning_frame

        cb = ReentrantCallbackGroup()
        self._mg_client = ActionClient(node, MoveGroup, "move_action", callback_group=cb)
        self._gripper_client = ActionClient(
            node, FollowJointTrajectory, "gripper_controller/follow_joint_trajectory",
            callback_group=cb)
        self._scene_client = node.create_client(
            ApplyPlanningScene, "apply_planning_scene", callback_group=cb)
        # v15: straight-line (Cartesian) moves for the short vertical hops.
        self._cart_client = node.create_client(
            GetCartesianPath, "compute_cartesian_path", callback_group=cb)
        self._exec_client = ActionClient(
            node, ExecuteTrajectory, "execute_trajectory", callback_group=cb)
        self._joint_positions = {}
        node.create_subscription(
            JointState, "joint_states", self._on_joint_states, 10, callback_group=cb)

        self._active_mg_goal = None
        self._active_grip_goal = None

    # ------------------------------------------------------------------
    # plumbing
    # ------------------------------------------------------------------

    def _on_joint_states(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    def wait_for_settle(self, max_wait_s: float = SETTLE_MAX_WAIT_S,
                        tol: float = SETTLE_TOL_RAD) -> bool:
        """Block until the tracked joint state has stopped changing.

        Compares two joint snapshots taken ``SETTLE_WINDOW_S`` apart and
        returns True once every tracked joint drifted less than ``tol`` rad.
        Returns False on timeout -- callers proceed anyway (the -4 retry is
        the second net); the wait is a latency optimisation, not a gate.
        """
        deadline = time.monotonic() + float(max_wait_s)
        joints = [n for n in self._joint_positions if n.endswith("_joint")]
        if not joints:
            time.sleep(SETTLE_WINDOW_S)  # no feedback yet: brief pause
            return False
        while time.monotonic() < deadline:
            before = {n: self._joint_positions.get(n) for n in joints}
            time.sleep(SETTLE_WINDOW_S)
            worst = 0.0
            for name, pos in before.items():
                if pos is None:
                    continue
                worst = max(worst, abs(self._joint_positions.get(name, pos) - pos))
            if worst < tol:
                return True
        return False

    def _wait(self, future, timeout_s: float):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s):
            return None
        return future.result()

    def wait_ready(self, timeout_s: float = 60.0) -> bool:
        ok = True
        for label, wait in (
            ("move_group action server", lambda: self._mg_client.wait_for_server(timeout_s)),
            ("gripper action server", lambda: self._gripper_client.wait_for_server(timeout_s)),
            ("apply_planning_scene service", lambda: self._scene_client.wait_for_service(timeout_s)),
            ("compute_cartesian_path service", lambda: self._cart_client.wait_for_service(timeout_s)),
            ("execute_trajectory action server", lambda: self._exec_client.wait_for_server(timeout_s)),
        ):
            if not wait():
                self._node.get_logger().error(f"{label} not available")
                ok = False
        return ok

    def wait_scene_service(self, timeout_s: float) -> bool:
        """Wait only for the planning-scene service (used by the startup
        station-scene builder; the action servers may still be coming up)."""
        return self._scene_client.wait_for_service(timeout_s)

    def wait_move_group(self, timeout_s: float) -> bool:
        """Wait only for the move_group action server."""
        return self._mg_client.wait_for_server(timeout_s)

    def cancel_all(self):
        """Safety hook: cancel any in-flight arm / gripper goal."""
        if self._active_mg_goal is not None:
            try:
                self._active_mg_goal.cancel_goal()
            except Exception:
                pass
        if self._active_grip_goal is not None:
            try:
                self._active_grip_goal.cancel_goal()
            except Exception:
                pass

    # ------------------------------------------------------------------
    # arm motions
    # ------------------------------------------------------------------

    def _plan_request(self, group: str, vel: float, accel: float) -> MotionPlanRequest:
        req = MotionPlanRequest()
        req.group_name = group
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnectkConfigDefault"
        req.num_planning_attempts = 25
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = float(vel)
        req.max_acceleration_scaling_factor = float(accel)
        start = RobotState()
        start.is_diff = True  # empty diff -> plan from the current state
        req.start_state = start
        return req

    def _send(self, req: MotionPlanRequest, timeout_s: float):
        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3
        goal.planning_options.replan_delay = 2.0

        gh = self._wait(self._mg_client.send_goal_async(goal), self.PLANNING_TIMEOUT_S)
        if gh is None:
            raise MotionError("move_group did not accept the goal in time")
        self._active_mg_goal = gh
        res = self._wait(gh.get_result_async(), timeout_s)
        self._active_mg_goal = None
        if res is None:
            gh.cancel_goal()
            raise MotionError("motion execution timed out")
        return res.result

    # v18: OMPL is a SAMPLING planner. 'Computed path is not valid ...'
    # (INVALID_MOTION_PLAN, error_code=-2) and PLANNING_FAILED (-1) are very
    # often one unlucky random sample -- a redundant elbow swing clipping
    # the bay cup, a served drink or the ds_column -- not a real blockage.
    # Field evidence 2026-12-18 (v17 tree, all stages otherwise healthy:
    # 5 orders ran, PLACE_SERVE passed every time):
    #   RETURN_HOME: joint goal failed: error_code=-2   (1 of 5 orders)
    #   DISPENSE:    joint goal failed: error_code=-2   (1 of 5 orders)
    # Re-sending the identical goal after the joint state has settled gives
    # the planner a fresh random seed and recovers the stage; a REAL
    # collision (goal genuinely in geometry) keeps failing all attempts and
    # surfaces as before. FAILURE (99999) is OMPL's generic 'could not
    # plan' and is equally sampling-dependent (it was the historic
    # PLACE_CUP abort code).
    RETRYABLE_MOTION_CODES = frozenset((
        -1,     # PLANNING_FAILED
        -2,     # INVALID_MOTION_PLAN ('Computed path is not valid')
        -4,     # CONTROL_FAILED (trajectory rejected at execution start)
        99999,  # FAILURE (generic OMPL planning failure)
    ))
    MOTION_ATTEMPTS = 3

    def _send_retrying(self, req: MotionPlanRequest, timeout_s: float,
                       label: str):
        """Send an OMPL plan+execute goal, retrying transient failures.

        error_code=-4 means the plan was fine but the EXECUTION was rejected:
        'Invalid Trajectory: start point deviates from current robot state'
        (arm still settling when the trajectory was validated). -2 / -1 /
        99999 mean the sampling planner failed to produce a valid path this
        round. Both classes recover by waiting for joint rest and
        re-sending (fresh OMPL sample); deterministic geometry problems
        (goal truly in collision) keep failing and surface as before.
        """
        self.wait_for_settle()
        last_code = None
        for attempt in range(self.MOTION_ATTEMPTS):
            result = self._send(req, timeout_s)
            code = result.error_code.val
            if code == result.error_code.SUCCESS:
                return
            last_code = code
            if (code in self.RETRYABLE_MOTION_CODES
                    and attempt < self.MOTION_ATTEMPTS - 1):
                self._node.get_logger().warning(
                    f"{label}: transient motion failure (error_code={code}); "
                    "waiting for joint rest and retrying ("
                    f"{attempt + 1}/{self.MOTION_ATTEMPTS - 1})")
                self.wait_for_settle(2.5)
                continue
            break
        raise MotionError(f"{label} failed: error_code={last_code}")

    def goto_pose(self, x, y, z, qx=1.0, qy=0.0, qz=0.0, qw=0.0,
                  frame: str = None, link: str = None,
                  vel: float = 0.35, accel: float = 0.35,
                  timeout_s: float = 120.0):
        """Move tool `link` to a Cartesian pose (tool-down by default)."""
        frame = frame or self._frame
        link = link or self._tool_link

        req = self._plan_request(self._arm_group, vel, accel)

        pc = PositionConstraint()
        pc.header.frame_id = frame
        pc.link_name = link
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.01]
        pc.constraint_region.primitives.append(sphere)
        pc.constraint_region.primitive_poses.append(
            Pose(position=Point(x=float(x), y=float(y), z=float(z))))
        pc.weight = 1.0

        oc = OrientationConstraint()
        oc.header.frame_id = frame
        oc.link_name = link
        oc.orientation = Quaternion(x=float(qx), y=float(qy), z=float(qz), w=float(qw))
        oc.absolute_x_axis_tolerance = 0.05
        oc.absolute_y_axis_tolerance = 0.05
        oc.absolute_z_axis_tolerance = 0.10
        oc.weight = 1.0

        cons = Constraints()
        cons.position_constraints = [pc]
        cons.orientation_constraints = [oc]
        req.goal_constraints = [cons]

        self._send_retrying(req, timeout_s, "pose goal")

    def goto_pose_straight(self, x, y, z, qx=1.0, qy=0.0, qz=0.0, qw=0.0,
                           frame: str = None, link: str = None,
                           vel: float = 0.25, accel: float = 0.25,
                           max_step: float = 0.008, jump_threshold: float = 3.0,
                           timeout_s: float = 120.0):
        """Straight-line Cartesian move to a pose (tool-down by default).

        v15 workhorse for the short vertical hops between the hover and the
        grasp height at a fixed (x, y). A MoveGroup/OMPL goal is a FREE-SPACE
        plan: for a target (almost) equal to the current pose RRT-Connect
        samples redundant elbow swings whose end states can clip the
        ds_column with the fingers ('Computed path is not valid ... ds_column
        vs left_finger_link' -> INVALID_MOTION_PLAN, error_code=-2), which
        flakily aborted PLACE_CUP. This method instead walks the tool along
        the straight segment in <= ``max_step`` increments with the
        orientation locked, has move_group validate every intermediate state
        against the planning scene, and executes the TOTG time-parameterized
        result through move_group's ``execute_trajectory`` action. Fails
        with MotionError (caller falls back to a free-space goal) if the
        computation is refused or the straight line cannot be completed.
        """
        frame = frame or self._frame
        link = link or self._tool_link

        def build_request() -> GetCartesianPath.Request:
            req = GetCartesianPath.Request()
            req.header.frame_id = frame
            req.start_state = RobotState()
            req.start_state.is_diff = True  # compute from the current state
            req.group_name = self._arm_group
            req.link_name = link
            req.waypoints = [Pose(
                position=Point(x=float(x), y=float(y), z=float(z)),
                orientation=Quaternion(x=float(qx), y=float(qy),
                                       z=float(qz), w=float(qw)))]
            req.max_step = float(max_step)
            req.jump_threshold = float(jump_threshold)
            req.avoid_collisions = True
            req.max_velocity_scaling_factor = float(vel)
            req.max_acceleration_scaling_factor = float(accel)
            return req

        # v17: wait for joint rest BEFORE computing, so the computed start
        # state matches what the controller will validate a moment later.
        self.wait_for_settle()
        last_code = None
        for attempt in range(self.MOTION_ATTEMPTS):
            resp = self._wait(self._cart_client.call_async(build_request()),
                              self.PLANNING_TIMEOUT_S)
            if resp is None:
                raise MotionError("compute_cartesian_path timed out")
            if resp.error_code.val != resp.error_code.SUCCESS:
                raise MotionError("compute_cartesian_path failed: "
                                  f"error_code={resp.error_code.val}")
            if resp.fraction < 0.99:
                # Geometry problem (blocked path), not a settling race:
                # retrying cannot help, the caller falls back to OMPL.
                raise MotionError(
                    f"cartesian path incomplete: fraction={resp.fraction:.2f}")
            if not resp.solution.joint_trajectory.points:
                return  # already at the target pose

            goal = ExecuteTrajectory.Goal()
            goal.trajectory = resp.solution
            gh = self._wait(self._exec_client.send_goal_async(goal),
                            self.PLANNING_TIMEOUT_S)
            if gh is None:
                raise MotionError("execute_trajectory did not accept the goal in time")
            self._active_mg_goal = gh  # cancelable via cancel_all()
            res = self._wait(gh.get_result_async(), timeout_s)
            self._active_mg_goal = None
            if res is None:
                gh.cancel_goal()
                raise MotionError("cartesian execution timed out")
            code = res.result.error_code.val
            if code == res.result.error_code.SUCCESS:
                return
            last_code = code
            if (code in self.RETRYABLE_MOTION_CODES
                    and attempt < self.MOTION_ATTEMPTS - 1):
                # v18: the path is recomputed from the live state on every
                # attempt (build_request() runs inside the loop), so a
                # transient -2/-4 rejection heals just like the OMPL ones.
                self._node.get_logger().warning(
                    "cartesian execution failed transiently "
                    f"(error_code={code}); recomputing the path and retrying "
                    f"({attempt + 1}/{self.MOTION_ATTEMPTS - 1})")
                self.wait_for_settle(2.5)
                continue
            break
        raise MotionError(f"cartesian execution failed: error_code={last_code}")

    def goto_joints(self, joint_values: dict, group: str = None,
                    vel: float = 0.35, accel: float = 0.35,
                    timeout_s: float = 120.0):
        """Move to explicit joint positions, e.g. the parking poses."""
        req = self._plan_request(group or self._arm_group, vel, accel)
        cons = Constraints()
        for name, value in joint_values.items():
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(value)
            jc.tolerance_above = 1e-3
            jc.tolerance_below = 1e-3
            jc.weight = 1.0
            cons.joint_constraints.append(jc)
        req.goal_constraints = [cons]
        self._send_retrying(req, timeout_s, "joint goal")

    def goto_named(self, state_name: str, group: str = None,
                   vel: float = 0.35, accel: float = 0.35,
                   timeout_s: float = 120.0):
        """Move to a named parking pose (home / watch / stow).

        Resolved CLIENT-side from NAMED_STATES: in Humble move_group does
        not look up SRDF state names inside MoveGroup action goals (a
        Constraints message carrying only a name yields 'Invalid goal
        constraints').
        """
        group = group or self._arm_group
        states = self.NAMED_STATES.get(group, {})
        if state_name not in states:
            raise MotionError(
                f"unknown named state {state_name!r} for group {group!r}")
        return self.goto_joints(states[state_name], group=group,
                                vel=vel, accel=accel, timeout_s=timeout_s)

    # ------------------------------------------------------------------
    # gripper
    # ------------------------------------------------------------------

    def gripper_move(self, finger_q: float, duration_s: float = 1.2) -> None:
        """Drive both fingers to the same offset (parallel gripper)."""
        target = float(finger_q)
        current = self._joint_positions.get("left_finger_joint", target)

        traj = JointTrajectory()
        traj.joint_names = ["left_finger_joint", "right_finger_joint"]
        p0 = JointTrajectoryPoint()
        p0.positions = [current, current]
        p0.time_from_start = _duration_msg(0.0)
        p1 = JointTrajectoryPoint()
        p1.positions = [target, target]
        p1.time_from_start = _duration_msg(duration_s)
        traj.points = [p0, p1]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        gh = self._wait(self._gripper_client.send_goal_async(goal), self.PLANNING_TIMEOUT_S)
        if gh is None:
            raise MotionError("gripper goal not accepted in time")
        self._active_grip_goal = gh
        res = self._wait(gh.get_result_async(), duration_s + 10.0)
        self._active_grip_goal = None
        if res is None:
            gh.cancel_goal()
            raise MotionError("gripper execution timed out")
        if res.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise MotionError(f"gripper execution failed: {res.result.error_code}")

    def open_gripper(self, finger_q: float) -> None:
        self.gripper_move(finger_q)

    def close_gripper(self, finger_q: float) -> None:
        self.gripper_move(finger_q)

    # ------------------------------------------------------------------
    # planning scene
    # ------------------------------------------------------------------

    def _apply(self, scene: PlanningScene) -> None:
        req = ApplyPlanningScene.Request()
        req.scene = scene  # Humble field name (ROS 1 called it planning_scene)
        fut = self._scene_client.call_async(req)
        resp = self._wait(fut, self.PLANNING_TIMEOUT_S)
        if resp is None:
            raise MotionError("apply_planning_scene timed out")
        if not resp.success:
            raise MotionError("apply_planning_scene refused the update")

    def _world_diff(self) -> PlanningScene:
        scene = PlanningScene()
        scene.is_diff = True
        return scene

    def add_static_objects(self, objects) -> None:
        """Apply the whole static station geometry in ONE planning-scene diff.

        ``objects`` is an iterable of dicts with keys: name, type
        ('box' | 'cylinder'), xyz (3 doubles), size (3 doubles, boxes) and
        radius + height (cylinders) -- the flat parallel arrays from
        station.yaml already expanded per object.
        """
        scene = self._world_diff()
        for o in objects:
            obj = CollisionObject()
            obj.header.frame_id = self._frame
            obj.id = o["name"]
            prim = SolidPrimitive()
            if str(o["type"]) == "cylinder":
                prim.type = SolidPrimitive.CYLINDER
                prim.dimensions = [float(o["height"]), float(o["radius"])]
            else:
                prim.type = SolidPrimitive.BOX
                prim.dimensions = [float(s) for s in o["size"]]
            obj.primitives = [prim]
            obj.primitive_poses = [Pose(position=Point(
                x=float(o["xyz"][0]), y=float(o["xyz"][1]),
                z=float(o["xyz"][2])))]
            obj.operation = CollisionObject.ADD
            scene.world.collision_objects.append(obj)
        self._apply(scene)

    def add_box(self, name: str, xyz, size, frame: str = None):
        scene = self._world_diff()
        obj = CollisionObject()
        obj.header.frame_id = frame or self._frame
        obj.id = name
        obj.operation = CollisionObject.ADD
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(size[0]), float(size[1]), float(size[2])]
        obj.primitives = [prim]
        obj.primitive_poses = [Pose(position=Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])))]
        obj.operation = CollisionObject.ADD
        scene.world.collision_objects.append(obj)
        self._apply(scene)

    def add_cylinder(self, name: str, xyz, radius: float, height: float,
                     frame: str = None):
        scene = self._world_diff()
        obj = CollisionObject()
        obj.header.frame_id = frame or self._frame
        obj.id = name
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.CYLINDER
        prim.dimensions = [float(height), float(radius)]
        obj.primitives = [prim]
        obj.primitive_poses = [Pose(position=Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])))]
        obj.operation = CollisionObject.ADD
        scene.world.collision_objects.append(obj)
        self._apply(scene)

    def remove_object(self, name: str, frame: str = None):
        scene = self._world_diff()
        obj = CollisionObject()
        obj.header.frame_id = frame or self._frame
        obj.id = name
        obj.operation = CollisionObject.REMOVE
        scene.world.collision_objects.append(obj)
        self._apply(scene)

    def attach_object(self, name: str, radius: float, height: float,
                      z_rel_gripper: float, frame: str = None):
        """Attach an existing world object to the gripper (grasped cup).

        The collision proxy keeps its top at the cup rim (where the
        fingers hold it) but its bottom is lifted by
        ATTACH_BOTTOM_CLEARANCE_M -- see the constant's comment for why
        the untrimmed proxy made every post-grasp lift fail with a
        colliding start state.
        """
        height_eff, z_rel_eff = _attach_proxy_geometry(
            height, z_rel_gripper, ATTACH_BOTTOM_CLEARANCE_M)
        scene = self._world_diff()
        aco = AttachedCollisionObject()
        aco.link_name = "gripper_base_link"
        aco.touch_links = ["gripper_base_link", "left_finger_link", "right_finger_link"]
        obj = CollisionObject()
        obj.header.frame_id = frame or "gripper_base_link"
        obj.id = name
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.CYLINDER
        prim.dimensions = [height_eff, float(radius)]
        obj.primitives = [prim]
        obj.primitive_poses = [Pose(position=Point(x=0.0, y=0.0, z=z_rel_eff))]
        obj.operation = CollisionObject.ADD
        aco.object = obj
        # Attached objects live in the RobotState message, not on
        # PlanningScene itself (PlanningScene has no such field).
        scene.robot_state = RobotState()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [aco]
        self._apply(scene)

    def detach_object(self, name: str, world_xyz, radius: float, height: float):
        """Detach the carried object and re-register it as a free world
        object at its release pose."""
        self.detach_only(name)
        self.add_cylinder(name, world_xyz, radius, height)

    def detach_only(self, name: str):
        """Detach without re-adding (abort cleanup: the physical cup stays
        where Gazebo left it and is removed from the planning scene)."""
        scene = self._world_diff()
        aco = AttachedCollisionObject()
        aco.link_name = "gripper_base_link"
        aco.object.id = name
        aco.object.operation = CollisionObject.REMOVE
        scene.robot_state = RobotState()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [aco]
        self._apply(scene)
