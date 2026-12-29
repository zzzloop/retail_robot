"""Inspect an already-running ROS1 graph and sample TRACER feedback, without commanding the chassis."""

import argparse
import json
import math
import socket
import threading
import time


STATUS = "/tracer_status"
TOPICS = (STATUS, "/tracer_rs_status", "/cmd_vel", "/odom")


def inspect_graph(master):
    publishers, subscribers, _ = master.getSystemState()
    sources = dict(publishers)
    consumers = dict(subscribers)
    types = dict(master.getTopicTypes())
    return {
        topic: {"type": types.get(topic), "publishers": sources.get(topic, []),
                "subscribers": consumers.get(topic, [])}
        for topic in TOPICS
    }


def sample_status(seconds):
    import rospy
    from tracer_msgs.msg import TracerStatus

    rospy.init_node("retail_chassis_observer", anonymous=True)
    readings = []
    lock = threading.Lock()

    def receive(message):
        with lock:
            readings.append((time.monotonic(), message.header.stamp.to_sec(),
                             message.linear_velocity, message.angular_velocity,
                             message.control_mode, message.base_state, message.fault_code))

    subscription = rospy.Subscriber(STATUS, TracerStatus, receive, queue_size=5)
    try:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not rospy.is_shutdown():
            time.sleep(0.05)
    finally:
        subscription.unregister()
    with lock:
        samples = list(readings)
    if len(samples) < 2:
        raise RuntimeError("底盘反馈不足两帧，无法检查更新情况")
    if not all(math.isfinite(v) for row in samples for v in row[1:4]):
        raise ValueError("底盘时间戳或速度反馈包含非有限数值")
    return {
        "samples": len(samples),
        "last_age_s": round(time.monotonic() - samples[-1][0], 3),
        "max_gap_s": round(max(b[0] - a[0] for a, b in zip(samples, samples[1:])), 3),
        "timestamps_increasing": all(b[1] > a[1] for a, b in zip(samples, samples[1:])),
        "max_abs_linear_velocity": max(abs(s[2]) for s in samples),
        "max_abs_angular_velocity": max(abs(s[3]) for s in samples),
        "control_modes": sorted({s[4] for s in samples}),
        "base_states": sorted({s[5] for s in samples}),
        "fault_codes": sorted({s[6] for s in samples}),
    }


def main():
    parser = argparse.ArgumentParser(description="检查现有底盘 ROS1 接口，只读")
    parser.add_argument("--seconds", type=float, default=3.0, help="反馈采样秒数，0 仅检查 ROS 图")
    args = parser.parse_args()
    if not 0 <= args.seconds <= 60:
        parser.error("--seconds 应在 0 到 60 之间")
    try:
        import rosgraph

        previous = socket.getdefaulttimeout()
        try:
            socket.setdefaulttimeout(4.0)
            graph = inspect_graph(rosgraph.Master("/retail_chassis_observer"))
        finally:
            socket.setdefaulttimeout(previous)
        print(json.dumps(graph, indent=2), flush=True)
        if not args.seconds:
            return
        if len(graph[STATUS]["publishers"]) != 1 or graph[STATUS]["type"] != "tracer_msgs/TracerStatus":
            parser.exit(1, "没有唯一且类型匹配的 /tracer_status 数据源，检查结束。\n")
        print(json.dumps(sample_status(args.seconds), indent=2))
    except ImportError as exc:
        parser.exit(1, f"ROS 消息环境缺失，请核对 tracer_ws/devel/setup.bash 和系统 Python。{exc}\n")
    except Exception as exc:
        parser.exit(1, f"底盘只读检查失败，{type(exc).__name__}: {exc}\n")


if __name__ == "__main__":
    main()
