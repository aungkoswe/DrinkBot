#!/usr/bin/env python3
"""DrinkBot Dispensing System (DS) controller -- simulated hardware.

Responsibilities (matching the product requirements):

* Activates and controls virtual pumps / valves driven by received
  instructions and prescribed quantities (req. 5).
* Bidirectional communication: jar-presence verification, dispensing
  authorization, quantity measurement via scale, completion
  acknowledgments and fault reporting (req. 6).
* Duplicate dispensing prevention through a one-time authorization
  token plus a completion ledger keyed on (order_id, step_seq) (req. 7).
* Synchronization with the arm: dispensing is gated on the arm being in
  its DISPENSE stage with a cup sitting in the bay (req. 7).
* Fault handling: latched vs auto-clearable faults, jam injection for
  testing, safety-stop interlock (req. 8).
* Modular: the virtual hardware below (Jar / pump loop) is isolated so a
  real driver can replace it behind the same ROS interfaces (req. 9).

Interfaces are documented in docs/INTERFACES.md and docs/DS_PROTOCOL.md.
"""

import hashlib
import random
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from drinkbot_msgs.action import DispenseIngredient
from drinkbot_msgs.msg import ArmStatus, DsStatus, JarStatus
from drinkbot_msgs.srv import DispenseAuthorize, ResetFaults, VerifyJar
from std_msgs.msg import Bool, String

from drinkbot_ds.states import ArmState, DSState, DsFault, LATCHED_FAULTS


class Jar:
    """One ingredient jar: pump, valve and load cell, simulated."""

    def __init__(self, jar_id, ingredient_id, capacity_g, level_g, flow_g_per_s):
        self.jar_id = jar_id
        self.ingredient_id = ingredient_id
        self.capacity_g = float(capacity_g)
        self.level_g = float(level_g)
        self.flow_g_per_s = float(flow_g_per_s)
        self.present = True
        self.faults = []

    def to_msg(self) -> JarStatus:
        m = JarStatus()
        m.jar_id = self.jar_id
        m.ingredient_id = self.ingredient_id
        m.present = self.present
        m.level_g = float(self.level_g)
        m.capacity_g = self.capacity_g
        m.flow_g_per_s = self.flow_g_per_s
        m.faults = list(self.faults)
        return m


class DispenseLedger:
    """Completion ledger: the duplicate-dispense guard (req. 7)."""

    def __init__(self):
        self._completed = {}
        self._lock = threading.Lock()

    def is_complete(self, order_id: str, step_seq: int) -> bool:
        with self._lock:
            return f"{order_id}:{step_seq}" in self._completed

    def record(self, order_id: str, step_seq: int, ingredient_id: str,
               dispensed_g: float) -> None:
        with self._lock:
            self._completed[f"{order_id}:{step_seq}"] = {
                "ingredient_id": ingredient_id,
                "dispensed_g": float(dispensed_g),
                "completed_at": time.time(),
            }

    def lookup(self, order_id: str, step_seq: int):
        with self._lock:
            return self._completed.get(f"{order_id}:{step_seq}")


class Authorization:
    __slots__ = ("token", "order_id", "step_seq", "ingredient_id",
                 "quantity_g", "created_ts", "used")

    def __init__(self, token, order_id, step_seq, ingredient_id, quantity_g):
        self.token = token
        self.order_id = order_id
        self.step_seq = int(step_seq)
        self.ingredient_id = ingredient_id
        self.quantity_g = float(quantity_g)
        self.created_ts = time.time()
        self.used = False


class DSController(Node):

    def __init__(self):
        super().__init__("ds_controller")

        # ---------------- parameters ----------------
        self.declare_parameter("control_rate_hz", 25.0)
        self.declare_parameter("jar_ids", ["jar_1"])
        self.declare_parameter("jar_ingredient_ids", ["water"])
        self.declare_parameter("jar_capacities_g", [2000.0])
        self.declare_parameter("jar_levels_g", [1800.0])
        self.declare_parameter("jar_flow_gps", [12.0])
        self.declare_parameter("scale_noise_g", 0.3)
        self.declare_parameter("dispense_timeout_factor", 1.8)
        self.declare_parameter("quantity_tolerance_g", 1.0)
        self.declare_parameter("stall_window_s", 3.0)
        self.declare_parameter("auth_ttl_s", 120.0)
        self.declare_parameter("require_arm_clear", True)
        self.declare_parameter("auth_secret", "drinkbot-ds-sim-secret")
        self.declare_parameter("fault_injection.jam_ingredient", "")
        self.declare_parameter("fault_injection.jam_after_g", 0.0)

        rate = float(self.get_parameter("control_rate_hz").value)
        self._dt = 1.0 / rate
        self._scale_noise = float(self.get_parameter("scale_noise_g").value)
        self._timeout_factor = float(self.get_parameter("dispense_timeout_factor").value)
        self._qty_tol = float(self.get_parameter("quantity_tolerance_g").value)
        self._stall_window = float(self.get_parameter("stall_window_s").value)
        self._auth_ttl = float(self.get_parameter("auth_ttl_s").value)
        self._require_arm_clear = bool(self.get_parameter("require_arm_clear").value)
        self._secret = str(self.get_parameter("auth_secret").value)
        self._jam_ingredient = str(self.get_parameter("fault_injection.jam_ingredient").value)
        self._jam_after_g = float(self.get_parameter("fault_injection.jam_after_g").value)

        ids = list(self.get_parameter("jar_ids").value)
        ings = list(self.get_parameter("jar_ingredient_ids").value)
        caps = list(self.get_parameter("jar_capacities_g").value)
        lvls = list(self.get_parameter("jar_levels_g").value)
        flows = list(self.get_parameter("jar_flow_gps").value)
        if not (len(ids) == len(ings) == len(caps) == len(lvls) == len(flows)):
            raise RuntimeError(
                "ds_params: jar_ids / jar_ingredient_ids / jar_capacities_g / "
                "jar_levels_g / jar_flow_gps must have the same length")
        self.jars = [
            Jar(i, ing, cap, lvl, flow)
            for i, ing, cap, lvl, flow in zip(ids, ings, caps, lvls, flows)
        ]

        # ---------------- state ----------------
        self._lock = threading.RLock()
        self.state = DSState.IDLE
        self.fault_code = ""
        self.message = "healthy"
        self.safety_stop = False
        self.bay_cup = ""
        self.arm_state = ArmState.IDLE
        self.arm_stage = ""
        self.active_order_id = ""
        self.active_step = 0
        self.ledger = DispenseLedger()
        self.auths = {}

        # ---------------- ROS interfaces ----------------
        self._latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._action_group = MutuallyExclusiveCallbackGroup()
        self._service_group = ReentrantCallbackGroup()

        self._dispense_server = ActionServer(
            self, DispenseIngredient, "ds/dispense",
            execute_callback=self._on_dispense,
            cancel_callback=self._on_cancel,
            callback_group=self._action_group,
        )

        self.create_service(DispenseAuthorize, "ds/authorize",
                            self._guarded(self._on_authorize),
                            callback_group=self._service_group)
        self.create_service(VerifyJar, "ds/verify_jar",
                            self._guarded(self._on_verify_jar),
                            callback_group=self._service_group)
        self.create_service(ResetFaults, "ds/reset_faults",
                            self._guarded(self._on_reset_faults),
                            callback_group=self._service_group)

        self._status_pub = self.create_publisher(DsStatus, "ds/status", 10)
        self.create_timer(0.5, self._publish_status, callback_group=self._service_group)

        self.create_subscription(ArmStatus, "arm_status", self._on_arm_status, 10,
                                 callback_group=self._service_group)
        self.create_subscription(Bool, "safety/stop_state", self._on_safety_stop,
                                 self._latched_qos, callback_group=self._service_group)
        self.create_subscription(String, "station/bay_cup", self._on_bay_cup,
                                 self._latched_qos, callback_group=self._service_group)

        self.get_logger().info(
            f"DS ready: {len(self.jars)} jars "
            f"({', '.join(j.ingredient_id for j in self.jars)}), rate={rate:.0f} Hz")

    # ------------------------------------------------------------------
    # subscriptions
    # ------------------------------------------------------------------

    def _on_arm_status(self, msg: ArmStatus):
        with self._lock:
            self.arm_state = msg.state
            self.arm_stage = msg.stage

    def _on_safety_stop(self, msg: Bool):
        with self._lock:
            if msg.data and not self.safety_stop:
                self.get_logger().warning("safety stop ENGAGED -- dispensing inhibited")
            self.safety_stop = msg.data

    def _on_bay_cup(self, msg: String):
        with self._lock:
            self.bay_cup = msg.data

    # ------------------------------------------------------------------
    # services
    # ------------------------------------------------------------------

    def _find_jar(self, jar_id: str, ingredient_id: str):
        if ingredient_id:
            for jar in self.jars:
                if jar.ingredient_id == ingredient_id:
                    return jar
            return None
        for jar in self.jars:
            if jar.jar_id == jar_id:
                return jar
        return None

    def _guarded(self, handler):
        """Service-callback fault containment.

        An exception escaping a service callback propagates out of the
        executor and KILLS the whole DS node -- one bad request then turns
        into a total outage (arm sees E_DS_UNREACHABLE on every later
        call). The guard keeps the node alive and returns a refused
        response carrying E_INTERNAL instead.
        """
        def wrapper(request, response):
            try:
                return handler(request, response)
            except Exception as exc:  # noqa: BLE001 -- containment, not silence
                self.get_logger().error(
                    f"{handler.__name__} crashed on "
                    f"{request.__class__.__name__}: {exc}")
                if hasattr(response, "ok"):
                    response.ok = False
                if hasattr(response, "token"):
                    response.token = ""
                if hasattr(response, "fault_code"):
                    response.fault_code = DsFault.E_INTERNAL
                if hasattr(response, "present"):
                    response.present = False
                if hasattr(response, "level_g"):
                    response.level_g = 0.0
                if hasattr(response, "capacity_g"):
                    response.capacity_g = 0.0
                if hasattr(response, "message"):
                    response.message = f"DS internal error: {exc}"
                return response
        return wrapper

    def _on_authorize(self, request, response):
        """Dispensing authorization (req. 6): single-use token bound to
        (order_id, step_seq) after jar + level + interlock checks."""
        with self._lock:
            response.token = ""
            response.fault_code = ""
            response.message = ""

            if self.safety_stop:
                response.fault_code = DsFault.E_SAFETY_STOP
                response.message = "safety stop engaged"
                self.get_logger().warning(f"authorize refused: {response.message}")
                return response
            if self.fault_code and self.fault_code in LATCHED_FAULTS:
                response.fault_code = self.fault_code
                response.message = f"latched fault {self.fault_code}, call /ds/reset_faults"
                return response
            if self.state == DSState.DISPENSING:
                response.fault_code = DsFault.E_BUSY
                response.message = "another dispense is in progress"
                return response
            if self.ledger.is_complete(request.order_id, request.step_seq):
                prior = self.ledger.lookup(request.order_id, request.step_seq)
                response.fault_code = DsFault.E_DUPLICATE_BLOCKED
                response.message = (
                    f"step already completed: {prior['ingredient_id']} "
                    f"{prior['dispensed_g']:.1f} g (duplicate request refused)")
                self.get_logger().warning(
                    f"duplicate authorize {request.order_id}#{request.step_seq}")
                return response
            if request.quantity_g <= 0.0:
                response.fault_code = DsFault.E_INVALID_QTY
                response.message = f"quantity must be > 0 (got {request.quantity_g})"
                return response

            # DispenseAuthorize carries NO jar_id (see srv definition) --
            # jars are keyed by ingredient_id; _find_jar resolves it.
            jar = self._find_jar("", request.ingredient_id)
            if jar is None:
                response.fault_code = DsFault.E_UNKNOWN_INGREDIENT
                response.message = f"no jar for ingredient {request.ingredient_id!r}"
                return response
            if not jar.present:
                jar.faults.append(DsFault.E_JAR_MISSING)
                response.fault_code = DsFault.E_JAR_MISSING
                response.message = f"{jar.jar_id} ({jar.ingredient_id}) not seated"
                self.get_logger().error(f"authorize refused: {response.message}")
                return response
            if jar.level_g < request.quantity_g - self._qty_tol:
                jar.faults.append(DsFault.E_JAR_LOW)
                response.fault_code = DsFault.E_JAR_LOW
                response.message = (
                    f"{jar.ingredient_id}: need {request.quantity_g:.1f} g, "
                    f"only {jar.level_g:.1f} g left")
                self.get_logger().error(f"authorize refused: {response.message}")
                return response

            token = hashlib.sha256(
                f"{request.order_id}|{request.step_seq}|{request.ingredient_id}|"
                f"{request.quantity_g:.3f}|{time.time_ns()}|{self._secret}".encode()
            ).hexdigest()[:16]
            self.auths[token] = Authorization(
                token, request.order_id, request.step_seq,
                request.ingredient_id, request.quantity_g)
            response.ok = True
            response.token = token
            response.message = "authorized"
            self.get_logger().info(
                f"authorized {request.order_id}#{request.step_seq} "
                f"{request.ingredient_id} {request.quantity_g:.1f} g -> token {token[:8]}...")
            return response

    def _on_verify_jar(self, request, response):
        with self._lock:
            jar = self._find_jar(request.jar_id, request.ingredient_id)
            if jar is None:
                response.ok = False
                response.present = False
                response.level_g = 0.0
                response.capacity_g = 0.0
                response.fault_code = DsFault.E_UNKNOWN_INGREDIENT
                response.message = f"no jar matches jar_id={request.jar_id!r} ingredient={request.ingredient_id!r}"
                return response
            response.present = jar.present
            response.level_g = float(jar.level_g)
            response.capacity_g = jar.capacity_g
            if not jar.present:
                response.fault_code = DsFault.E_JAR_MISSING
                response.message = f"{jar.jar_id} not seated"
            elif jar.level_g <= self._qty_tol:
                response.fault_code = DsFault.E_JAR_LOW
                response.message = f"{jar.ingredient_id} effectively empty ({jar.level_g:.1f} g)"
            else:
                response.fault_code = ""
                response.message = "jar ok"
            response.ok = jar.present and jar.level_g > self._qty_tol
            return response

    def _on_reset_faults(self, request, response):
        with self._lock:
            cleared = self.fault_code
            self.fault_code = ""
            self.message = "faults cleared by operator"
            for jar in self.jars:
                jar.faults.clear()
            if self.state == DSState.FAULT:
                self.state = DSState.IDLE
            response.ok = True
            response.message = f"cleared {cleared or 'no'} latched fault(s)"
            self.get_logger().info(response.message)
            return response

    # ------------------------------------------------------------------
    # dispense action
    # ------------------------------------------------------------------

    def _on_cancel(self, goal_handle) -> CancelResponse:
        self.get_logger().info("dispense cancel requested")
        return CancelResponse.ACCEPT

    def _fail(self, goal_handle, result, code, message, jar=None):
        """Common fault path: latch if required, abort the goal."""
        self.get_logger().error(f"dispense FAULT {code}: {message}")
        with self._lock:
            self.fault_code = code
            self.message = message
            if code in LATCHED_FAULTS:
                self.state = DSState.FAULT
            else:
                self.state = DSState.IDLE
            if jar is not None and code in LATCHED_FAULTS and code not in jar.faults:
                jar.faults.append(code)
            self.active_order_id = ""
            self.active_step = 0
        result.success = False
        result.fault_code = code
        result.message = message
        result.dispensed_g = 0.0
        goal_handle.abort()
        return result

    def _on_dispense(self, goal_handle) -> DispenseIngredient.Result:
        goal = goal_handle.request
        result = DispenseIngredient.Result()
        feedback = DispenseIngredient.Feedback()

        with self._lock:
            # --- ledger: duplicate prevention (req. 7) ---
            if self.ledger.is_complete(goal.order_id, goal.step_seq):
                prior = self.ledger.lookup(goal.order_id, goal.step_seq)
                return self._fail(
                    goal_handle, result, DsFault.E_DUPLICATE_BLOCKED,
                    f"step already completed: {prior['ingredient_id']} "
                    f"{prior['dispensed_g']:.1f} g; refusing duplicate dispense")

            # --- token validation (single use, bound to the step) ---
            auth = self.auths.get(goal.token)
            if auth is None or auth.used:
                return self._fail(goal_handle, result, DsFault.E_AUTH_INVALID,
                                  "token missing, reused or unknown")
            if (auth.order_id != goal.order_id or auth.step_seq != goal.step_seq
                    or auth.ingredient_id != goal.ingredient_id
                    or abs(auth.quantity_g - goal.quantity_g) > 1e-6):
                return self._fail(goal_handle, result, DsFault.E_AUTH_INVALID,
                                  "token does not match this dispense request")
            if time.time() - auth.created_ts > self._auth_ttl:
                self.auths.pop(goal.token, None)
                return self._fail(goal_handle, result, DsFault.E_AUTH_EXPIRED,
                                  "authorization expired, request a new one")
            auth.used = True

            jar = self._find_jar("", goal.ingredient_id)
            if jar is None:
                return self._fail(goal_handle, result,
                                  DsFault.E_UNKNOWN_INGREDIENT,
                                  f"no jar for ingredient {goal.ingredient_id!r}")
            if not jar.present:
                return self._fail(goal_handle, result, DsFault.E_JAR_MISSING,
                                  f"{jar.jar_id} not seated", jar=jar)

            self.state = DSState.VERIFYING
            self.active_order_id = goal.order_id
            self.active_step = goal.step_seq
            self.get_logger().info(
                f"dispense start {goal.order_id}#{goal.step_seq} "
                f"{goal.ingredient_id} {goal.quantity_g:.1f} g (jar {jar.jar_id})")

            # --- arm / cup gate: synchronization with the arm (req. 7) ---
            if self.safety_stop:
                return self._fail(goal_handle, result, DsFault.E_SAFETY_STOP,
                                  "safety stop engaged")
            if not self.bay_cup:
                return self._fail(goal_handle, result, DsFault.E_NO_CUP_IN_BAY,
                                  "no cup present in the dispensing bay")
            if self._require_arm_clear and not (
                    self.arm_state == ArmState.EXECUTING
                    and self.arm_stage == "DISPENSE"):
                return self._fail(
                    goal_handle, result, DsFault.E_ARM_NOT_CLEAR,
                    f"arm state {self.arm_state}/{self.arm_stage!r} is not "
                    "in its DISPENSE watch position")

        # --- metered dispensing (req. 5: pumps/valves by prescribed quantity) ---
        with self._lock:
            self.state = DSState.DISPENSING
        target = float(goal.quantity_g)
        dispensed = 0.0
        stall_since = None
        last_mark = 0.0
        deadline = time.time() + (target / max(jar.flow_g_per_s, 1e-6)) * self._timeout_factor
        t_end = deadline
        result.dispensed_g = 0.0

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self._reset_idle()
                goal_handle.canceled()
                result.success = False
                result.fault_code = ""
                result.message = "dispense cancelled by client (pumps closed)"
                self.get_logger().warning(result.message)
                return result

            time.sleep(self._dt)
            jammed = (self._jam_ingredient == jar.ingredient_id
                      and dispensed >= self._jam_after_g > 0.0)

            with self._lock:
                if self.safety_stop:
                    return self._fail(goal_handle, result, DsFault.E_SAFETY_STOP,
                                      "safety stop engaged mid-dispense (pumps closed)",
                                      jar=jar)
                if not jammed:
                    step = jar.flow_g_per_s * self._dt
                    jar.level_g = max(0.0, jar.level_g - step)
                    dispensed += step + random.gauss(0.0, self._scale_noise * 0.1)
                    dispensed = min(dispensed, target + self._qty_tol)
                if jar.level_g <= 0.0:
                    return self._fail(goal_handle, result, DsFault.E_JAR_EMPTY,
                                      f"{jar.jar_id} ran dry mid-dispense "
                                      f"({dispensed:.1f}/{target:.1f} g)", jar=jar)
                if dispensed >= last_mark + self._qty_tol:
                    last_mark = dispensed
                    stall_since = None
                else:
                    stall_since = stall_since or time.time()
                    if time.time() - stall_since > self._stall_window:
                        return self._fail(goal_handle, result,
                                          DsFault.E_SCALE_NO_PROGRESS,
                                          f"scale stalled at {dispensed:.1f} g "
                                          "(possible jam / valve stuck)", jar=jar)
                if time.time() > t_end:
                    return self._fail(goal_handle, result, DsFault.E_PUMP_TIMEOUT,
                                      f"dispense timeout at {dispensed:.1f}/{target:.1f} g",
                                      jar=jar)

            feedback.state = DSState.DISPENSING
            feedback.dispensed_g = dispensed
            feedback.target_g = target
            feedback.flow_g_per_s = jar.flow_g_per_s
            goal_handle.publish_feedback(feedback)

            if dispensed >= target - self._qty_tol:
                break

        # --- completion acknowledgment (req. 6) ---
        actual = min(max(dispensed, 0.0), target)
        with self._lock:
            self.ledger.record(goal.order_id, goal.step_seq,
                               goal.ingredient_id, actual)
            self.state = DSState.COMPLETE
            self.message = (f"dispensed {actual:.1f} g of {goal.ingredient_id} "
                            f"for {goal.order_id}#{goal.step_seq}")
            self.active_order_id = ""
            self.active_step = 0
        self.get_logger().info(
            f"dispense complete {goal.order_id}#{goal.step_seq}: "
            f"{actual:.1f} g of {goal.ingredient_id} (target {target:.1f} g)")

        result.success = True
        result.dispensed_g = actual
        result.fault_code = ""
        result.message = self.message
        goal_handle.succeed()
        self._reset_idle()
        return result

    def _reset_idle(self):
        with self._lock:
            if self.state in (DSState.DISPENSING, DSState.COMPLETE):
                self.state = DSState.IDLE
                self.message = "healthy"

    # ------------------------------------------------------------------
    # status
    # ------------------------------------------------------------------

    def _publish_status(self):
        msg = DsStatus()
        with self._lock:
            msg.state = self.state
            msg.safety_stop = self.safety_stop
            msg.active_order_id = self.active_order_id
            msg.active_step = self.active_step
            msg.fault_code = self.fault_code
            msg.message = self.message
            msg.jars = [jar.to_msg() for jar in self.jars]
        self._status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DSController()
    executor = MultiThreadedExecutor(num_threads=8)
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
