#!/usr/bin/env python3
"""DrinkBot MenuOS stand-in.

Workflow orchestration (req. 1/3): MenuOS owns orders, recipes and
ingredient quantities. It resolves a recipe (plus size scaling) into
explicit ingredient steps, hands the order to the Robotic Arm System via
the ``/robot/process_order`` action and streams the order lifecycle back
on ``/menuos/order_status``.

Orders arrive on the ``/menuos/create_order`` service -- exactly the
endpoint a real MenuOS platform (or a REST/MQTT bridge) would call -- and
are processed FIFO so multiple orders queue up naturally (continuous
commercial operation, req. 9).
"""

import threading
import time
from collections import deque

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from drinkbot_msgs.action import ProcessOrder
from drinkbot_msgs.msg import OrderStatus
from drinkbot_msgs.srv import CreateOrder

STATUS_QUEUED = "QUEUED"
STATUS_IN_PROGRESS = "IN_PROGRESS"
STATUS_SUCCEEDED = "SUCCEEDED"
STATUS_FAILED = "FAILED"


class Order:
    __slots__ = ("order_id", "recipe_id", "size_scale", "steps",
                 "status", "stage", "progress", "message")

    def __init__(self, order_id, recipe_id, size_scale, steps):
        self.order_id = order_id
        self.recipe_id = recipe_id
        self.size_scale = float(size_scale)
        self.steps = steps  # list of "ingredient:grams" strings
        self.status = STATUS_QUEUED
        self.stage = ""
        self.progress = 0.0
        self.message = "queued"


class MenuOSNode(Node):

    def __init__(self):
        # automatically_declare_parameters_from_overrides=True is REQUIRED:
        # the recipes.* parameters arrive via recipes.yaml and are never
        # declared explicitly; without this flag get_parameters_by_prefix()
        # would return nothing ("0 recipes").
        super().__init__("menuos", automatically_declare_parameters_from_overrides=True)

        self._size_min = float(self._get_param("size_scale_min", 0.5))
        self._size_max = float(self._get_param("size_scale_max", 2.0))
        self._goal_timeout = float(self._get_param("goal_timeout_s", 900.0))

        self.recipes = self._load_recipes()

        self._cb_group = MutuallyExclusiveCallbackGroup()
        self._io_group = ReentrantCallbackGroup()

        self._orders_client = ActionClient(self, ProcessOrder, "robot/process_order",
                                           callback_group=self._io_group)
        self._status_pub = self.create_publisher(OrderStatus, "menuos/order_status", 10)

        self.create_service(CreateOrder, "menuos/create_order", self._on_create_order,
                            callback_group=self._cb_group)

        # FIFO order queue + single worker -> orders execute sequentially
        # while new ones keep being accepted (continuous operation).
        self._queue = deque()
        self._queue_cv = threading.Condition()
        self._order_seq = 0
        self._worker = threading.Thread(target=self._run_queue, daemon=True)
        self._worker.start()

        names = ", ".join(sorted(self.recipes))
        self.get_logger().info(f"MenuOS ready ({len(self.recipes)} recipes: {names})")

    # ------------------------------------------------------------------
    # parameters
    # ------------------------------------------------------------------

    def _get_param(self, name, default):
        """Fetch a parameter whether it arrived via YAML (already
        auto-declared) or needs declaring with the default."""
        if self.has_parameter(name):
            return self.get_parameter(name).value
        return self.declare_parameter(name, default).value

    # ------------------------------------------------------------------
    # recipes
    # ------------------------------------------------------------------

    def _load_recipes(self):
        """Rebuild the recipe table from nested parameters
        (recipes.<id>.display_name / recipes.<id>.steps)."""
        params = self.get_parameters_by_prefix("recipes")
        recipes = {}
        for key, param in params.items():
            recipe_id, _, field = key.partition(".")
            if field == "display_name":
                recipes.setdefault(recipe_id, {})["display_name"] = param.value
            elif field == "steps":
                recipes.setdefault(recipe_id, {})["steps"] = list(param.value)
        for recipe_id, recipe in recipes.items():
            if "steps" not in recipe:
                self.get_logger().error(f"recipe {recipe_id} has no steps -- ignored")
        return {k: v for k, v in recipes.items() if "steps" in v}

    def _publish(self, order: Order):
        msg = OrderStatus()
        msg.order_id = order.order_id
        msg.recipe_id = order.recipe_id
        msg.status = order.status
        msg.stage = order.stage
        msg.progress = float(order.progress)
        msg.message = order.message
        self._status_pub.publish(msg)

    # ------------------------------------------------------------------
    # order intake (the endpoint a real MenuOS platform would call)
    # ------------------------------------------------------------------

    def _on_create_order(self, request, response):
        recipe = self.recipes.get(request.recipe_id)
        if recipe is None:
            response.accepted = False
            response.order_id = ""
            response.message = (
                f"unknown recipe {request.recipe_id!r}; available: "
                + ", ".join(sorted(self.recipes)))
            self.get_logger().warning(response.message)
            return response

        scale = float(request.size_scale)
        if not (self._size_min <= scale <= self._size_max):
            response.accepted = False
            response.order_id = ""
            response.message = (f"size_scale {scale} outside "
                                f"[{self._size_min}, {self._size_max}]")
            return response

        with self._queue_cv:
            self._order_seq += 1
            order_id = f"ORD-{self._order_seq:06d}"
            steps = []
            for raw in recipe["steps"]:
                ingredient, _, grams = raw.partition(":")
                scaled = float(grams) * scale
                steps.append(f"{ingredient.strip()}:{scaled:.1f}")
            order = Order(order_id, request.recipe_id, scale, steps)
            self._queue.append(order)
            # v18: read the queue rank while still holding the lock. The FIFO
            # worker wakes on notify() and can pop this very order before the
            # reply is built, so a later len() raced between 'position 0'
            # (already picked up) and 'position 1' (still queued) for the
            # SAME situation (field, 2026-12-18: both forms appeared for
            # first-of-session orders). The rank is now deterministic and
            # 1-based: 1 = front of the line (the arm starts it as soon as
            # it is free), 2 = second in line, ... .
            position = len(self._queue)
            self._queue_cv.notify()
        self._publish(order)
        self.get_logger().info(
            f"order {order_id} queued: {request.recipe_id} x{scale:.2f} "
            f"[{', '.join(steps)}]")
        response.accepted = True
        response.order_id = order_id
        response.message = f"queued at position {position}"
        return response

    # ------------------------------------------------------------------
    # FIFO worker -> Robotic Arm System
    # ------------------------------------------------------------------

    def _run_queue(self):
        while True:
            with self._queue_cv:
                while not self._queue:
                    self._queue_cv.wait()
                order = self._queue.popleft()
            # One broken order must never kill the FIFO worker thread.
            try:
                self._execute(order)
            except Exception as exc:  # noqa: BLE001 -- last-resort guard
                order.status = STATUS_FAILED
                order.message = f"menuos worker error: {exc}"
                self._publish(order)
                self.get_logger().error(f"{order.order_id}: {order.message}")

    def _execute(self, order: Order):
        if not self._orders_client.wait_for_server(30.0):
            order.status = STATUS_FAILED
            order.message = "robotic arm system unavailable"
            self._publish(order)
            self.get_logger().error(f"{order.order_id}: {order.message}")
            return

        order.status = STATUS_IN_PROGRESS
        order.message = "dispatched to arm system"
        self._publish(order)

        goal = ProcessOrder.Goal()
        goal.order_id = order.order_id
        goal.recipe_id = order.recipe_id
        goal.size_scale = order.size_scale
        goal.steps = list(order.steps)

        # rclpy delivers action feedback through a callback: the goal handle
        # itself has no 'feedback' attribute (that was the ROS 1 API).
        latest_fb = {"feedback": None}
        fb_lock = threading.Lock()

        def _on_feedback(fb_msg):
            with fb_lock:
                latest_fb["feedback"] = fb_msg.feedback

        sent = threading.Event()
        fut = self._orders_client.send_goal_async(goal, feedback_callback=_on_feedback)
        fut.add_done_callback(lambda _f: sent.set())
        if not sent.wait(10.0):
            order.status = STATUS_FAILED
            order.message = "arm system did not accept the goal"
            self._publish(order)
            return
        goal_handle = fut.result()
        if goal_handle is None:  # action server rejected the goal
            order.status = STATUS_FAILED
            order.message = "arm system rejected the order"
            self._publish(order)
            self.get_logger().error(f"{order.order_id}: {order.message}")
            return

        result_ready = threading.Event()
        fut = goal_handle.get_result_async()
        fut.add_done_callback(lambda _f: result_ready.set())
        deadline = time.time() + self._goal_timeout
        while not result_ready.wait(1.0):
            if time.time() > deadline:
                goal_handle.cancel_goal()
                order.status = STATUS_FAILED
                order.message = "arm system exceeded the order timeout"
                self._publish(order)
                self.get_logger().error(f"{order.order_id}: {order.message}")
                return
            # Stream arm feedback into the MenuOS status feed while waiting.
            with fb_lock:
                latest = latest_fb["feedback"]
            if latest is not None and latest.stage != order.stage:
                order.stage = latest.stage
                order.progress = latest.progress
                order.message = latest.message
                self._publish(order)

        result = fut.result().result
        if result.success:
            order.status = STATUS_SUCCEEDED
            order.stage = "DONE"
            order.progress = 1.0
            lines = ", ".join(
                f"{item.ingredient_id}:{item.dispensed_g:.1f}g"
                for item in result.dispensed)
            order.message = f"served ({lines})"
            self.get_logger().info(f"{order.order_id} SUCCEEDED: {lines}")
        else:
            order.status = STATUS_FAILED
            # v18: report the FAILING stage, not the last streamed one.
            # result.stage_reached is the arm-side stage at abort time (e.g.
            # RETURN_HOME after the drink was already placed on the tray,
            # or DISPENSE right after PLACE_CUP); previously the stage field
            # kept the last feedback stage (PLACE_SERVE / PLACE_CUP) and
            # disagreed with the 'failed at ...' message on /menuos/
            # order_status (field, 2026-12-18).
            order.stage = result.stage_reached or order.stage
            order.message = (f"failed at {result.stage_reached or '?'}: "
                             f"{result.message} "
                             f"[{', '.join(result.fault_codes) or 'no code'}]")
            self.get_logger().error(f"{order.order_id} FAILED: {order.message}")
        self._publish(order)


def main(args=None):
    rclpy.init(args=args)
    node = MenuOSNode()
    executor = MultiThreadedExecutor(num_threads=6)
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
