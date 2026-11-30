#!/usr/bin/env python3
"""Read patrol points from YAML and wait for each NavigateToPose result."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from visualization_msgs.msg import Marker, MarkerArray
import yaml


def load_config(path):
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("configuration must be a mapping")
    order, points = data.get("order"), data.get("points")
    if not isinstance(order, list) or not order:
        raise ValueError("order must be a nonempty list")
    if not isinstance(points, dict):
        raise ValueError("points must be a mapping")
    for name in order:
        if not isinstance(name, str) or name not in points:
            raise ValueError(f"unknown point in order: {name!r}")
    for name, point in points.items():
        if not isinstance(name, str) or not isinstance(point, dict):
            raise ValueError("each point needs a name and x/y/yaw mapping")
        for key in ("x", "y", "yaw"):
            value = point.get(key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{name}.{key} must be a finite number")
    for key, default in (("server_timeout_sec", 30.0), ("goal_timeout_sec", 180.0)):
        value = data.setdefault(key, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be positive and finite")
    for key, default in (("frame_id", "map"), ("action_name", "/navigate_to_pose")):
        value = data.setdefault(key, default)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{key} must be a nonempty string")
    return data


class PatrolNode(Node):
    def __init__(self, config):
        super().__init__("training_patrol")
        self.config = config
        self.client = ActionClient(self, NavigateToPose, config["action_name"])
        self.goal_handle = None
        self.current = None
        self.finished = {}
        self.last_feedback_time = -math.inf
        self.robot_pose = None
        self.pose_subscription = self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.receive_pose, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.markers = self.create_publisher(MarkerArray, "/patrol_waypoints", qos)
        self.create_timer(1.0, self.publish_markers)

    def receive_pose(self, message):
        if message.header.frame_id == self.config["frame_id"]:
            self.robot_pose = message.pose.pose

    def publish_markers(self):
        array = MarkerArray()
        for index, name in enumerate(dict.fromkeys(self.config["order"])):
            point = self.config["points"][name]
            status = self.finished.get(name)
            color = (0.1, 0.8, 0.2) if status == "SUCCEEDED" else (0.2, 0.5, 1.0)
            if name == self.current:
                color = (1.0, 0.6, 0.05)
            if status and status != "SUCCEEDED":
                color = (1.0, 0.1, 0.1)
            for label in (False, True):
                marker = Marker()
                marker.header.frame_id = self.config["frame_id"]
                marker.header.stamp = self.get_clock().now().to_msg()
                marker.ns = "patrol_labels" if label else "patrol_points"
                marker.id = index
                marker.type = Marker.TEXT_VIEW_FACING if label else Marker.SPHERE
                marker.action = Marker.ADD
                marker.pose.position.x = float(point["x"])
                marker.pose.position.y = float(point["y"])
                marker.pose.position.z = 0.25 if label else 0.07
                marker.pose.orientation.w = 1.0
                marker.scale.x = marker.scale.y = 0.16
                marker.scale.z = 0.23 if label else 0.16
                marker.color.r, marker.color.g, marker.color.b = color
                marker.color.a = 1.0
                marker.text = f"{index + 1}:{name}"
                array.markers.append(marker)
        if self.robot_pose is not None:
            robot = Marker()
            robot.header.frame_id = self.config["frame_id"]
            robot.header.stamp = self.get_clock().now().to_msg()
            robot.ns = "patrol_robot_pose"
            robot.id = 0
            robot.type = Marker.ARROW
            robot.action = Marker.ADD
            robot.pose = self.robot_pose
            robot.scale.x, robot.scale.y, robot.scale.z = 0.4, 0.18, 0.18
            robot.color.r, robot.color.g, robot.color.b, robot.color.a = 0.1, 0.7, 0.9, 1.0
            array.markers.append(robot)
        self.markers.publish(array)

    def feedback(self, message):
        now = time.monotonic()
        if now - self.last_feedback_time >= 3.0:
            feedback = message.feedback
            self.get_logger().info(
                f"TRACK {self.current}: remaining={feedback.distance_remaining:.2f}m "
                f"recoveries={feedback.number_of_recoveries}")
            self.last_feedback_time = now

    def cancel_current(self):
        if self.goal_handle is not None and rclpy.ok():
            future = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            if not future.done() or not future.result().goals_canceling:
                self.get_logger().error("Cancellation was not acknowledged; check Nav2 before another run")

    def visit(self, name):
        point = self.config["points"][name]
        self.current = name
        self.last_feedback_time = -math.inf
        self.publish_markers()
        pose = PoseStamped()
        pose.header.frame_id = self.config["frame_id"]
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(point["x"])
        pose.pose.position.y = float(point["y"])
        pose.pose.orientation.z = math.sin(point["yaw"] / 2.0)
        pose.pose.orientation.w = math.cos(point["yaw"] / 2.0)
        goal = NavigateToPose.Goal()
        goal.pose = pose
        started = time.monotonic()
        future = self.client.send_goal_async(goal, feedback_callback=self.feedback)
        rclpy.spin_until_future_complete(self, future)
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.goal_handle = None
            return {"name": name, "status": "REJECTED", "elapsed_sec": time.monotonic() - started}
        self.get_logger().info(f"ACCEPTED {name}; waiting for final result (not arrival yet)")
        result_future = self.goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=self.config["goal_timeout_sec"])
        if not result_future.done():
            self.cancel_current()
            self.goal_handle = None
            return {"name": name, "status": "TIMEOUT", "elapsed_sec": time.monotonic() - started}
        wrapped = result_future.result()
        names = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_ABORTED: "ABORTED",
                 GoalStatus.STATUS_CANCELED: "CANCELED"}
        status = names.get(wrapped.status, f"UNEXPECTED_STATUS_{wrapped.status}")
        self.goal_handle = None
        return {"name": name, "status": status, "action_status": wrapped.status,
                "error_code": int(wrapped.result.error_code), "error_msg": wrapped.result.error_msg,
                "elapsed_sec": time.monotonic() - started}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--results", type=Path, default=Path("patrol_results.json"))
    parser.add_argument("--check-config", action="store_true")
    args, ros_args = parser.parse_known_args()
    try:
        config = load_config(args.config)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    if args.check_config:
        print(yaml.safe_dump(config, sort_keys=False, allow_unicode=True))
        return 0
    if args.results.exists():
        parser.error(f"result file already exists: {args.results}; choose a new path")
    summary = {"config": str(args.config.resolve()),
               "config_sha256": hashlib.sha256(args.config.read_bytes()).hexdigest(),
               "order": config["order"], "failure_policy": "stop", "results": [],
               "all_succeeded": False, "failure_reason": ""}
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = PatrolNode(config)
    code = 1
    try:
        if not node.get_parameter("use_sim_time").value:
            raise ValueError("simulation patrol requires --ros-args -p use_sim_time:=true")
        node.get_logger().info(f"CONFIG {args.config.resolve()}")
        node.get_logger().info("ORDER " + " -> ".join(config["order"]))
        if not node.client.wait_for_server(timeout_sec=config["server_timeout_sec"]):
            raise RuntimeError("NavigateToPose server is unavailable")
        deadline = time.monotonic() + config["server_timeout_sec"]
        while node.get_clock().now().nanoseconds == 0:
            if time.monotonic() >= deadline:
                raise RuntimeError("no simulation clock received")
            rclpy.spin_once(node, timeout_sec=0.1)
        for index, name in enumerate(config["order"], 1):
            node.get_logger().info(f"START [{index}/{len(config['order'])}] {name}: {config['points'][name]}")
            result = node.visit(name)
            summary["results"].append(result)
            node.finished[name] = result["status"]
            node.current = None
            node.publish_markers()
            node.get_logger().info(f"RESULT {name}: {result['status']} "
                                   f"elapsed={result['elapsed_sec']:.1f}s "
                                   f"error_code={result.get('error_code')} {result.get('error_msg', '')}")
            if result["status"] != "SUCCEEDED":
                summary["failure_reason"] = f"{name}: {result['status']}"
                node.get_logger().error("PATROL FAILED; stop policy, remaining points will not be sent")
                break
        else:
            summary["all_succeeded"] = True
            node.get_logger().info("PATROL ALL_SUCCEEDED: every waypoint returned SUCCEEDED")
            code = 0
    except KeyboardInterrupt:
        summary["failure_reason"] = "interrupted by user"
        node.cancel_current()
        node.get_logger().warning("PATROL CANCELED by user; not all succeeded")
        code = 130
    except Exception as exc:
        summary["failure_reason"] = str(exc)
        node.cancel_current()
        node.get_logger().error(f"PATROL FAILED: {exc}")
    finally:
        summary["not_attempted"] = config["order"][len(summary["results"]):]
        args.results.parent.mkdir(parents=True, exist_ok=True)
        args.results.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        node.get_logger().info(f"RESULTS {args.results.resolve()}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
