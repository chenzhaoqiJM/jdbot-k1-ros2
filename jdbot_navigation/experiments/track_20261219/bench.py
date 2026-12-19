"""Run an isolated Nav2 FollowPath bench. No chassis driver, no /cmd_vel endpoint."""

import argparse
import json
import math
import os
import signal
import subprocess
import time
from collections import deque
from math import atan2, cos, pi, sin
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from tf2_ros import TransformBroadcaster

clock = time.monotonic


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=["A", "B", "C"])
    parser.add_argument("config", type=Path)
    parser.add_argument(
        "--output",
        type=Path,
        required=True,
        help="New directory for the log and measurements",
    )
    args = parser.parse_args()
    cfg = str(args.config.resolve(strict=True))
    args.output.mkdir(parents=True, exist_ok=False)
    tag = str(args.output / "run")
    mirror, bias, lag = {
        "A": (0.19, 0.0, 0.12),
        "B": (-0.22, 0.05, 0.13),
        "C": (0.135, 0.02, 0.155),
    }[args.case]
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="185")
    duration = 19
    data = {"v": [], "p": [], "u": [], "ref": []}
    rclpy.init()
    n = rclpy.create_node("path_bench")
    tf = TransformBroadcaster(n)
    wpub = n.create_publisher(Odometry, "/odom_base", 1)
    lpub = n.create_publisher(Odometry, "/odom", 1)
    client = ActionClient(n, FollowPath, "follow_path")
    cmd = (0.0, 0.0)
    history = deque()

    def command(m):
        nonlocal cmd
        cmd = (m.linear.x, m.angular.z)
        data["v"].append([clock(), *cmd])

    n.create_subscription(Twist, "/bench/output", command, 10)
    n.create_subscription(
        Twist,
        "/bench/raw",
        lambda m: data["u"].append([clock(), m.linear.x, m.angular.z]),
        10,
    )
    x = y = h = v = w = fv = fw = 0.0
    last = nextscan = clock()

    # Apply command delay, motor deadband and a 100 ms response time.
    def step():
        nonlocal last, x, y, h, v, w, fv, fw, nextscan
        t = clock()
        dt = min(0.075, t - last)
        last = t
        history.append((t, *cmd))
        while len(history) > 1 and history[1][0] <= t - lag:
            history.popleft()
        _, a, b = history[0]
        if 0.001 < abs(b) < 0.05:
            b = math.copysign(0.05, b)
        if 0.001 < abs(a) < 0.01:
            a = math.copysign(0.01, a)
        alpha = 1 - math.exp(-dt / 0.10)
        v += alpha * (a - v)
        w += alpha * (b - w)
        x += v * cos(h + 0.5 * w * dt) * dt
        y += v * sin(h + 0.5 * w * dt) * dt
        h += (w + bias * v) * dt
        m = Odometry()
        m.header.frame_id = "odom"
        m.child_frame_id = "base_footprint"
        m.header.stamp = n.get_clock().now().to_msg()
        m.pose.pose.position.x = x
        m.pose.pose.position.y = y
        m.pose.pose.orientation.z = sin(h / 2)
        m.pose.pose.orientation.w = cos(h / 2)
        m.twist.twist.linear.x = v
        m.twist.twist.angular.z = w
        wpub.publish(m)
        # Emulate the observed scan cadence and velocity filter, without simulating laser returns.
        if t >= nextscan:
            nextscan = t + 0.078
            fv += 0.35 * (v - fv)
            fw += 0.35 * (w - fw)
            m.twist.twist.linear.x = fv
            m.twist.twist.angular.z = fw
            lpub.publish(m)
            tr = TransformStamped()
            tr.header = m.header
            tr.child_frame_id = m.child_frame_id
            tr.transform.translation.x = x
            tr.transform.translation.y = y
            tr.transform.rotation = m.pose.pose.orientation
            tf.sendTransform(tr)
            data["p"].append([t, x, y, h, v, w])

    n.create_timer(0.01, step)

    def wait(check, limit):
        until = clock() + limit
        while not check():
            if clock() > until:
                raise TimeoutError("timeout")
            rclpy.spin_once(n, timeout_sec=0.015)

    def run():
        wait(lambda: client.server_is_ready(), 24)
        wait(lambda: "Managed nodes are active" in Path(tag + ".log").read_text(), 18)
        goal = FollowPath.Goal()
        goal.path.header.frame_id = "odom"
        goal.path.header.stamp = n.get_clock().now().to_msg()
        goal.controller_id = "FollowPath"
        goal.goal_checker_id = "goal_checker"
        for i in range(51):
            a = i * 0.05
            b = mirror * (1 - cos(2 * pi * a / 2.5))
            phi = atan2(mirror * 2 * pi / 2.5 * sin(2 * pi * a / 2.5), 1.0)
            m = PoseStamped()
            m.header = goal.path.header
            m.pose.position.x = a
            m.pose.position.y = b
            m.pose.orientation.z = sin(phi / 2)
            m.pose.orientation.w = cos(phi / 2)
            goal.path.poses.append(m)
            data["ref"].append([a, b, phi])
        data["start"] = clock()
        future = client.send_goal_async(goal)
        wait(future.done, 5)
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError("goal rejected")
        future = handle.get_result_async()
        try:
            wait(future.done, duration)
        except TimeoutError:
            handle.cancel_goal_async()
        data["status"] = future.result().status if future.done() else -1
        data["end"] = clock()
        wait(lambda: clock() - data["end"] > 1.0, 2)
        print(
            tag,
            "status",
            data["status"],
            "end",
            x,
            y,
            h,
            "time",
            data["end"] - data["start"],
            flush=True,
        )

    procs = []

    def launch(package, exe, args):
        path = Path(get_package_prefix(package)) / "lib" / package / exe
        procs.append(
            subprocess.Popen(
                [str(path), "--ros-args", *args],
                stdout=log,
                stderr=log,
                start_new_session=True,
            )
        )

    try:
        # Reserve domain 185 for this single test. Never attach to an existing stack.
        if (
            client.wait_for_server(timeout_sec=1.0)
            or n.count_publishers("/bench/output")
            or n.count_subscribers("/cmd_vel")
            or any(name != "path_bench" for name in n.get_node_names())
        ):
            raise RuntimeError("Bench domain already in use")
        with open(tag + ".log", "w") as log:
            launch(
                "nav2_controller",
                "controller_server",
                [
                    "--params-file",
                    cfg,
                    "-r",
                    "cmd_vel:=/bench/raw",
                ],
            )
            launch(
                "nav2_velocity_smoother",
                "velocity_smoother",
                [
                    "--params-file",
                    cfg,
                    "-r",
                    "cmd_vel:=/bench/raw",
                    "-r",
                    "cmd_vel_smoothed:=/bench/output",
                ],
            )
            launch(
                "nav2_lifecycle_manager",
                "lifecycle_manager",
                [
                    "-p",
                    "autostart:=true",
                    "-p",
                    "node_names:=[controller_server,velocity_smoother]",
                ],
            )
            run()
    finally:
        for p in procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in procs:
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        Path(tag + ".json").write_text(json.dumps(data))
        n.destroy_node()
        rclpy.shutdown()

    if data["status"] != 4:
        raise RuntimeError("FollowPath did not succeed")
    p = np.array(data["p"])
    p = p[p[:, 0] >= data["start"]]
    r = np.array(data["ref"])[:, :2]
    # Project each pose onto all line segments and retain the closest point.
    a = r[1:] - r[:-1]
    off = p[:, None, 1:3] - r[None, :-1, :]
    fraction = np.clip((off * a).sum(2) / (a * a).sum(1), 0, 1)
    err = 100 * np.linalg.norm(off - fraction[:, :, None] * a, axis=2).min(1)
    print(
        "RMS / p95 / maximum [cm]",
        np.round([np.sqrt(np.mean(err**2)), np.percentile(err, 95), err.max()], 3),
    )
    print(
        "Control deadline warnings",
        Path(tag + ".log").read_text().count("Control loop missed"),
    )


if __name__ == "__main__":
    main()
