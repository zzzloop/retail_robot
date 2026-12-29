"""Start and supervise the retail BPX hardware stack without the old console."""

import argparse
import fcntl
import os
from pathlib import Path
import pwd
import re
import shutil
import signal
import subprocess
import time
from xmlrpc.client import Error as XmlRpcError, ServerProxy

from check_bpx import MasterTransport
from bpx_execution import RETAIL_COMMAND_TOPIC


ROOT = Path(__file__).resolve().parents[1]
SYSTEM_PYTHON = "/usr/bin/python3"
MASTER = "http://127.0.0.1:11311/"
CAMERAS = {"/data/left_eye_image", "/data/left_wrist_image", "/data/right_wrist_image"}
MOTORS = {"/feedback_feetech_joint_states", "/feedback_damiao_joint_states"}
BUSY_TOPICS = CAMERAS | MOTORS | {"/command_joint_states", RETAIL_COMMAND_TOPIC, "/cmd_vel"}
BUSY_COMMANDS = {
    "bpx_execution.py", "bpx_policy_bridge.py", "damiao_motor_node", "feetech_motor_node",
    "teleop_robot_bridge_node", "wrist_camera_node", "tracer_base_node",
}


def say(message):
    print(f"[零售 BPX] {message}", flush=True)


def ros_state():
    try:
        with ServerProxy(MASTER, transport=MasterTransport()) as master:
            code, message, state = master.getSystemState("/retail_bpx_startup")
    except ConnectionRefusedError:
        return None
    if code != 1:
        raise RuntimeError(f"ROS master 检查失败：{message}")
    return state


def require_idle():
    for file in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            argv = file.read_bytes().decode(errors="replace").split("\0")
        except OSError:
            continue
        busy = {Path(arg).name for arg in argv[:4]} & BUSY_COMMANDS
        if any(Path(arg).name == "check_bpx.py" for arg in argv[:3]) and {"--monitor", "--order-inference"}.intersection(argv):
            busy.add("旧的零售 BPX 监看进程")
        if busy:
            raise RuntimeError(f"已有相关进程：{', '.join(sorted(busy))}（PID {file.parent.name}）")
    graph = ros_state()
    if graph:
        conflict = BUSY_TOPICS.intersection(topic for topic, nodes in graph[0] if nodes)
        if conflict:
            raise RuntimeError(f"已有相关 ROS 发布者：{', '.join(sorted(conflict))}")
    return graph


def damiao_can(requested, net_root=Path("/sys/class/net")):
    interfaces = []
    for link in net_root.iterdir():
        try:
            if (link / "type").read_text().strip() != "280":
                continue
            device = (link / "device").resolve(strict=True).name
        except OSError:
            continue
        matches = link.name == requested if requested else device == "c320000.mttcan"
        if matches:
            interfaces.append(link.name)
    if len(interfaces) != 1:
        raise RuntimeError("未找到唯一的达妙 CAN 接口。确认硬件后可显式指定 --damiao-can。")
    return interfaces[0]


def prepare_damiao_can(interface):
    def details():
        return subprocess.check_output(["ip", "-details", "link", "show", "dev", interface],
                                       text=True, timeout=3)

    def configured(output):
        return (re.search(r"<[^>]*\bUP\b[^>]*>", output) is not None
                and re.search(r"\bbitrate 1000000\b", output) is not None)

    status = details()
    if "link/can" not in status or re.search(r"can state (BUS-OFF|SLEEPING)", status):
        raise RuntimeError(f"达妙 CAN {interface} 状态异常")
    if not configured(status):
        if re.search(r"<[^>]*\bUP\b[^>]*>", status):
            raise RuntimeError(f"达妙 CAN {interface} 已启动且速率不符，保留当前链路")
        subprocess.run(["ip", "link", "set", "dev", interface, "type", "can", "bitrate", "1000000"],
                       check=True, timeout=3)
        subprocess.run(["ip", "link", "set", "dev", interface, "up"], check=True, timeout=3)
    status = details()
    if not configured(status) or re.search(r"can state (BUS-OFF|SLEEPING|STOPPED)", status):
        raise RuntimeError(f"达妙 CAN {interface} 未进入正常工作状态")


class Startup:
    def __init__(self, operator):
        self.operator = operator
        self.children = []
        self.stopping = False

    def _command(self, setup, argv, root):
        prefix = []
        home = Path("/root") if root else Path(self.operator.pw_dir)
        if not root and os.geteuid() == 0:
            prefix = ["setpriv", f"--reuid={self.operator.pw_uid}", f"--regid={self.operator.pw_gid}",
                      "--init-groups", "--no-new-privs"]
            # Older Jetson builds cannot expand "all" on a newer kernel. Drop only the set bits.
            with open("/proc/self/status", encoding="utf-8") as status:
                inherited = next((line.split(":", 1)[1] for line in status if line.startswith("CapInh:")), None)
            if inherited is None:
                raise RuntimeError("无法读取启动进程的 Linux 继承权限")
            mask = int(inherited, 16)
            if mask:
                removals = (f"-cap_{bit}" for bit in range(mask.bit_length()) if mask & (1 << bit))
                prefix.append("--inh-caps=" + ",".join(removals))
            prefix.append("--")
        env = dict(os.environ, HOME=str(home), ROS_HOME=str(home / ".ros"), ROS_MASTER_URI=MASTER,
                   PYTHONUNBUFFERED="1", RETAIL_BPX_OWNER_PID=str(os.getpid()))
        if not root:
            env.update(USER=self.operator.pw_name, LOGNAME=self.operator.pw_name)
        # The workspace is sourced by its owner for vision and policy, and by the motor driver user for motor launch.
        cmd = [*prefix, "bash", "-c", 'source "$1" || exit $?; shift; exec "$@"',
               "bpx-start", str(setup), *argv]
        return cmd, env

    def check_execution(self, setup, execution):
        cmd, env = self._command(setup, [*execution, "--check"], root=False)
        subprocess.run(cmd, env=env, check=True, timeout=12)

    def launch(self, name, setup, argv, root=False):
        say("启动 " + name)
        cmd, env = self._command(setup, argv, root)
        process = subprocess.Popen(cmd, env=env, start_new_session=True, stdin=subprocess.DEVNULL)
        self.children.append((name, process))

    def check_processes(self):
        for name, process in self.children:
            code = process.poll()
            if code is not None:
                raise RuntimeError(f"{name} 已退出（{code}）")

    def wait_for(self, predicate, label):
        deadline = time.monotonic() + 15
        while not self.stopping:
            self.check_processes()
            state = ros_state()
            if state is not None and predicate(state):
                return
            if time.monotonic() >= deadline:
                raise RuntimeError(f"等待 {label} 超时")
            time.sleep(.15)
        raise InterruptedError("现场停止启动")

    @staticmethod
    def _stop(name, process):
        if process.poll() is None:
            say("停止 " + name)
            try:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=15)
            except ProcessLookupError:
                pass
            except subprocess.TimeoutExpired:
                say(f"{name} 未确认退出，请现场核对进程与硬件状态")

    def stop_bridge(self):
        for name, process in self.children:
            if name == "零售策略桥":
                self._stop(name, process)

    def shutdown(self):
        for name, process in reversed(self.children):
            self._stop(name, process)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-secured", action="store_true", help="现场已固定并隔离底盘驱动")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--manual-delivery", dest="manual_delivery", action="store_true",
                       help="分段调试（默认），手动推行并在货架和前台停稳后确认")
    modes.add_argument("--bench-pick", dest="manual_delivery", action="store_false", help="固定台架，仅验证单臂抓取")
    parser.set_defaults(manual_delivery=True)
    parser.add_argument("--waist-secured", action="store_true", help="Eyou 未上电且腰部已固定在 BPX 配置姿态")
    parser.add_argument("--ros-root", type=Path, help="机器人 ROS 工作区的上级目录，默认为操作员的 ~/ROS")
    parser.add_argument("--config", type=Path, default=ROOT / "config.lan.yaml")
    parser.add_argument("--policy-config", type=Path)
    parser.add_argument("--damiao-can", help="现场已确认的达妙 SocketCAN 接口")
    parser.add_argument("--check", action="store_true", help="检查环境、配置和运行中的节点，随后退出")
    args = parser.parse_args()
    if not args.check and (not args.base_secured or os.geteuid() != 0):
        parser.error("实机启动使用 sudo 运行，并指定 --base-secured")
    try:
        operator = pwd.getpwnam(os.environ.get("SUDO_USER") or pwd.getpwuid(os.getuid()).pw_name)
        if operator.pw_uid == 0:
            raise RuntimeError("请从工控机现场普通用户终端使用 sudo 启动")
        if os.geteuid() == 0 and not shutil.which("setpriv"):
            raise RuntimeError("系统缺少 util-linux 的 setpriv")
        ros = (args.ros_root or Path(operator.pw_dir) / "ROS").resolve()
        control_setup = ros / "humanoid_control_ws/devel/setup.bash"
        vision_setup = ros / "tele_ws/devel/setup.bash"
        for path in (control_setup, vision_setup, Path("/dev/usbmotor")):
            if not path.exists():
                raise FileNotFoundError(f"找不到 {path}")
        execution = [SYSTEM_PYTHON, str(ROOT / "scripts/bpx_execution.py"),
                     "--base-secured", "--config", str(args.config.resolve()),
                     "--command-topic", RETAIL_COMMAND_TOPIC]
        if args.waist_secured:
            execution.append("--waist-secured")
        if args.manual_delivery:
            execution.append("--manual-delivery")
        if args.policy_config:
            execution += ["--policy-config", str(args.policy_config.resolve())]
        mode_label = "手动移动 · 分段调试" if args.manual_delivery else "固定台架"
        stack = Startup(operator)
        stack.check_execution(control_setup, execution)
        motor_launch = ["roslaunch", "--log", str(ROOT / "bpx/config/retail_motors.launch"),
                        "command_topic:=" + RETAIL_COMMAND_TOPIC]
        if args.check:
            require_idle()
            say(f"检查通过。运行模式 {mode_label}，达妙 CAN 接口 {damiao_can(args.damiao_can)}")
            return

        with open("/run/lock/retail-bpx-startup.lock", "a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            existing_master = require_idle()
            interface = damiao_can(args.damiao_can)
            signal.signal(signal.SIGINT, lambda *_: setattr(stack, "stopping", True))
            signal.signal(signal.SIGTERM, lambda *_: setattr(stack, "stopping", True))
            motors_started = False
            try:
                if existing_master is None:
                    stack.launch("ROS master", control_setup, ["roscore"])
                stack.wait_for(lambda _: True, "ROS master")
                stack.launch("腕部相机", control_setup, ["roslaunch", "wrist_camera", "wrist_camera.launch"])
                stack.launch("头部相机桥", vision_setup, ["roslaunch", "teleop_robot_bridge", "bringup.launch"])
                stack.wait_for(lambda state: CAMERAS <= set(dict(state[0])), "三路相机话题")
                prepare_damiao_can(interface)
                if stack.stopping:
                    return
                say("电机详细日志写入 ROS 日志目录 /root/.ros/log")
                stack.launch("Feetech 电机", control_setup, [*motor_launch, "feetech:=true"], root=True)
                motors_started = True
                stack.wait_for(lambda state: "/feedback_feetech_joint_states" in dict(state[0]), "Feetech 反馈")
                stack.launch("Damiao 电机", control_setup,
                             [*motor_launch, "feetech:=false", "servo_port:=" + interface], root=True)
                stack.wait_for(lambda state: MOTORS <= set(dict(state[0])), "双臂驱动反馈")
                stack.launch("零售策略桥", control_setup, execution)
                say(f"运行模式 {mode_label}")
                say("在零售管理员页确认订单。离开前先结束订单并支撑机械臂，再按 Ctrl+C 停止驱动。")
                while not stack.stopping:
                    stack.check_processes()
                    time.sleep(.2)
            except InterruptedError:
                pass
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                if not motors_started:
                    raise
                stack.stop_bridge()
                say(f"{exc}。策略桥已请求停用。请现场检查并支撑机械臂，再按 Ctrl+C 停止其余驱动。")
                while not stack.stopping:
                    time.sleep(.2)
            finally:
                stack.shutdown()
    except (OSError, ValueError, ImportError, RuntimeError, XmlRpcError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"零售 BPX 启动失败：{exc}\n")


if __name__ == "__main__":
    main()
