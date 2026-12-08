#!/usr/bin/env python3
"""Record a planar ROS odometry run and calculate its return-to-start error."""

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import select
import sys
import time
from zoneinfo import ZoneInfo


@dataclass(frozen=True)
class Pose:
    time_ns: int
    x: float
    y: float
    yaw: float
    frame: str
    child: str

    @classmethod
    def from_message(cls, message):
        position = message.pose.pose.position
        quaternion = message.pose.pose.orientation
        if not all(math.isfinite(v) for v in (
            position.x, position.y, quaternion.x, quaternion.y, quaternion.z, quaternion.w
        )):
            raise ValueError("non-finite pose")
        x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
        norm = x*x + y*y + z*z + w*w
        if norm < 1e-12:
            raise ValueError("invalid orientation")
        yaw = math.atan2(2*(w*z + x*y), norm - 2*(y*y + z*z))
        stamp = message.header.stamp
        return cls(stamp.sec * 10**9 + stamp.nanosec, position.x, position.y,
                   yaw, message.header.frame_id, message.child_frame_id)


class OdometryRecorder:
    def __init__(self):
        self.latest = None
        self.last_received = None
        self.samples = []
        self.error = None

    def receive(self, message):
        try:
            pose = Pose.from_message(message)
        except ValueError:
            return
        if pose.time_ns <= 0 or not pose.frame or not pose.child:
            return
        self.latest = pose
        self.last_received = time.monotonic()
        if not self.samples:
            return
        previous = self.samples[-1]
        if (pose.frame, pose.child) != (previous.frame, previous.child) or pose.time_ns < previous.time_ns:
            self.error = "里程计时间戳倒退或坐标系发生变化，请重新录制。"
        elif pose.time_ns > previous.time_ns:
            self.samples.append(pose)

    def current_pose(self):
        if self.latest is None or time.monotonic() - self.last_received > .5:
            raise RuntimeError("最近 0.5 秒内没有有效里程计，请检查 CAPO。")
        return self.latest


def wait_for_enter(node, recorder):
    import rclpy

    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.02)
        if recorder.error:
            raise RuntimeError(recorder.error)
        if select.select([sys.stdin], [], [], 0)[0]:
            if not sys.stdin.readline():
                raise RuntimeError("终端输入已关闭。")
            return
    raise RuntimeError("ROS 2 已退出。")


def write_results(samples, output, topic):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    first, last = samples[0], samples[-1]
    x = [pose.x - first.x for pose in samples]
    y = [pose.y - first.y for pose in samples]
    elapsed = [(pose.time_ns - first.time_ns) / 1e9 for pose in samples]
    closure = math.hypot(x[-1], y[-1])
    heading_error = math.degrees(math.atan2(math.sin(last.yaw - first.yaw), math.cos(last.yaw - first.yaw)))
    length = sum(math.hypot(b.x-a.x, b.y-a.y) for a, b in zip(samples, samples[1:]))
    gap = max(b - a for a, b in zip(elapsed, elapsed[1:]))
    summary = {
        "topic": topic, "frame_id": first.frame, "child_frame_id": first.child,
        "samples": len(samples), "duration_s": elapsed[-1], "max_sample_gap_s": gap,
        "estimated_path_length_m": length, "closure_x_m": x[-1], "closure_y_m": y[-1],
        "closure_position_m": closure, "closure_heading_deg": heading_error,
        "closure_percent_of_estimated_length": 100 * closure / length if length > 1e-6 else None,
    }
    output.mkdir(parents=True, exist_ok=False)
    with (output / "trajectory.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("stamp_ns", "elapsed_s", "x_odom_m", "y_odom_m", "yaw_rad", "x_from_start_m", "y_from_start_m"))
        for pose, seconds, dx, dy in zip(samples, elapsed, x, y):
            writer.writerow((pose.time_ns, seconds, pose.x, pose.y, pose.yaw, dx, dy))
    (output / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    fig, ax = plt.subplots(figsize=(8, 6), constrained_layout=True)
    ax.plot(x, y, color="#22649d", linewidth=1.8, label="CAPO odometry")
    ax.scatter([0], [0], s=65, color="#22863a", label="Start", zorder=4)
    ax.scatter([x[-1]], [y[-1]], s=80, marker="x", color="#b52837", label="End", zorder=5)
    ax.plot([0, x[-1]], [0, y[-1]], linestyle="--", color="#b52837", linewidth=1)
    ax.set(xlabel="X from start (m)", ylabel="Y from start (m)",
           title=f"Odometry loop: {closure:.3f} m closure, {heading_error:+.2f} deg heading")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(alpha=.3)
    ax.legend()
    fig.savefig(output / "trajectory.png", dpi=170)
    plt.close(fig)
    print(f"平面闭合误差 {closure:.4f} m，航向差 {heading_error:+.2f}°，里程计路径长度 {length:.3f} m。")
    if gap > .5:
        print(f"记录曾中断 {gap:.2f} s，请检查数据连续性。")
    print(f"结果目录 {output}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/SMX/Odom_2D")
    parser.add_argument("--output", type=Path, help="new output directory")
    args = parser.parse_args()
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    stamp = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S_%f")
    output = args.output or Path.home() / "marsdog_odom_runs" / stamp
    recorder = OdometryRecorder()
    rclpy.init(args=[])
    node = rclpy.create_node("marsdog_odom_closure_recorder")
    try:
        node.create_subscription(Odometry, args.topic, recorder.receive, qos_profile_sensor_data)
        print(f"等待里程计 {args.topic} ...", flush=True)
        deadline = time.monotonic() + 10
        while recorder.latest is None and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
        recorder.current_pose()
        print("请让狗在地面标记的起点停稳，再按回车开始。", flush=True)
        wait_for_enter(node, recorder)
        recorder.samples.append(recorder.current_pose())
        print("正在录制。回到同一地面标记并停稳后，按回车结束。", flush=True)
        wait_for_enter(node, recorder)
        recorder.current_pose()
        if len(recorder.samples) < 2:
            raise RuntimeError("有效轨迹样本不足，请重新录制。")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    write_results(recorder.samples, output, args.topic)


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, RuntimeError, OSError) as exc:
        print(exc or "已取消录制。", file=sys.stderr)
        raise SystemExit(1)
