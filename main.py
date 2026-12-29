import argparse
import asyncio
import logging
import os
import shutil
import sys
from math import isfinite
from pathlib import Path


def ensure_order_environment():
    # Noetic uses system Python 3.8. Only the order process needs the newer environment.
    if sys.version_info >= (3, 10):
        return
    conda = os.getenv("CONDA_EXE") or shutil.which("conda")
    if conda and not os.getenv("RETAIL_CONDA_RETRY"):
        os.environ["RETAIL_CONDA_RETRY"] = "1"
        print(f"当前解释器为 {sys.executable}，改用 retail_robot 环境启动订单进程。", flush=True)
        os.execv(conda, [conda, "run", "--no-capture-output", "-n", "retail_robot",
                         "python", str(Path(__file__).resolve()), *sys.argv[1:]])
    sys.exit(f"当前解释器 {sys.executable} 为 Python {sys.version.split()[0]}，订单程序需要 3.10+。"
             "请先运行 conda activate retail_robot，再启动 main.py。")


if __name__ == "__main__":
    ensure_order_environment()

import yaml

from hardware.mock import MockRobot
from hardware.robot import load_real_robot
from navigation.external import load_external_navigation
from navigation.manual import ManualNavigation
from navigation.mock import MockNavigation
from server_client import ServerClient
from task_engine import TaskEngine
from vla.client import ARMS, OpenPIClient
from vla.completion import pick_settings
from vla.executor import ActionExecutor
from vla.mock import MockVLA


ROOT = Path(__file__).resolve().parent
CAMERA_NAMES = {"head", "left_wrist", "right_wrist"}


def positive(value):
    return type(value) in {int, float} and isfinite(value) and value > 0


def positive_integer(value):
    return type(value) is int and value > 0


def prepare_config(config):
    nav, hardware, vla = (config[k] for k in ("navigation_mode", "hardware_mode", "vla_mode"))
    if nav not in {"mock", "manual", "external"} or hardware not in {"mock", "real"} or vla not in {"mock", "openpi"}:
        raise ValueError("导航、硬件或 VLA 模式无效")
    real = hardware == "real"
    if real and (config["real_motion_enabled"] is not True or vla != "openpi" or nav == "mock"):
        raise ValueError("实机需明确启用动作、配置 OpenPI 并选择 manual 或 external 导航")
    if not real and (nav == "external" or vla != "mock"):
        raise ValueError("模拟硬件仅支持 MockVLA 与 mock/manual 导航")
    auth_mode = config.get("robot_auth", "token")
    if auth_mode == "ip":
        config["robot_token"] = None
    elif auth_mode == "token":
        config["robot_token"] = os.getenv("RETAIL_ROBOT_TOKEN") or config.get("robot_token")
        if not config["robot_token"] or (real and config["robot_token"] == "local-demo-robot"):
            raise ValueError("令牌模式须配置独立的 robot_token；实验室请使用最新 config.lan.yaml")
    else:
        raise ValueError("robot_auth 必须为 ip 或 token")

    for key in ("poll_seconds", "request_timeout_seconds", "lease_seconds", "hardware_call_timeout_seconds",
                "operator_timeout_seconds", "base_stop_timeout_seconds"):
        if not positive(config[key]):
            raise ValueError(f"{key} 必须为有限正数")
    if config["lease_seconds"] <= config["poll_seconds"] + config["request_timeout_seconds"]:
        raise ValueError("lease_seconds 须大于 poll_seconds 与 request_timeout_seconds 之和")
    interval = config["camera_preview_seconds"]
    if interval != 0 and not positive(interval):
        raise ValueError("camera_preview_seconds 必须为 0 或有限正数")

    settings, mock = config["vla"], config["mock"]
    for key in ("state_dim", "action_dim", "action_horizon"):
        if not real:
            settings[key] = mock[key]
        if not positive_integer(settings[key]):
            raise ValueError(f"vla.{key} 必须为正整数")
    if not positive_integer(settings["execute_steps"]) or settings["execute_steps"] > settings["action_horizon"]:
        raise ValueError("execute_steps 必须在 1 至 action_horizon 之间")
    for key in ("control_hz", "inference_timeout_seconds", "action_max_age_seconds"):
        if not positive(settings[key]):
            raise ValueError(f"vla.{key} 必须为有限正数")
    if settings["action_max_age_seconds"] <= (settings["execute_steps"] - 1) / settings["control_hz"]:
        raise ValueError("动作有效期必须覆盖配置的执行步数")
    if real:
        check_model_fields(settings)
    elif not (positive_integer(mock["complete_after_steps"]) and positive(mock["inference_seconds"])):
        raise ValueError("模拟抓取步数和推理时间必须为正数")
    if nav == "mock" and not positive(config["navigation"]["move_seconds"]):
        raise ValueError("navigation.move_seconds 必须为有限正数")

    pick = config["pick"]
    if pick["mode"] not in ({"manual", "feedback"} if real else {"mock", "manual"}):
        raise ValueError("抓取完成判定方式与硬件模式不兼容")
    if not positive_integer(pick["stable_samples"]) or not positive(pick["timeout_seconds"]):
        raise ValueError("抓取稳定采样数与超时必须为正数")
    profiles = pick.get("arm_profiles", {})
    if not isinstance(profiles, dict) or set(profiles) - set(ARMS):
        raise ValueError("pick.arm_profiles 只接受 left 和 right 配置")
    fields = {"transport_joints", "joint_tolerance", "max_joint_speed", "gripper_ranges"}
    if any(not isinstance(profile, dict) or set(profile) - fields for profile in profiles.values()):
        raise ValueError("手臂配置只接受运输关节、误差阈值、速度阈值和夹爪反馈范围")
    for arm in ARMS:
        check_pick_profile(pick_settings(pick, arm))
    return config


def check_pick_profile(pick):
    joints = pick["transport_joints"]
    if joints is not None:
        if (not isinstance(joints, list) or not joints or
                any(type(j) not in {int, float} or not isfinite(j) for j in joints)):
            raise ValueError("transport_joints 必须是有限关节值列表")
        if not positive(pick["joint_tolerance"]) or not positive(pick["max_joint_speed"]):
            raise ValueError("配置运输关节后须指定位置容差和关节速度阈值")
    if pick["mode"] == "feedback":
        ranges = pick["gripper_ranges"]
        if joints is None or not isinstance(ranges, dict) or not ranges:
            raise ValueError("自动完成判定需要真实运输姿态、关节阈值和夹爪反馈区间")
        for limits in ranges.values():
            if (not isinstance(limits, list) or len(limits) != 2
                    or any(type(v) not in {int, float} or not isfinite(v) for v in limits)
                    or limits[0] > limits[1]):
                raise ValueError("gripper_ranges 须为已标定的最小值和最大值")


def check_model_fields(settings):
    fields = settings["fields"]
    images = fields["cameras"]
    top = [fields["state"], fields["prompt"]]
    if fields["image_container"] is None:
        top.extend(images.values())
    else:
        top.append(fields["image_container"])
    names = [*top, *images.values(), fields["actions"]]
    if any(not isinstance(s, str) or not s for s in names):
        raise ValueError("请按实际 OpenPI 策略填写非空输入与输出字段")
    if not images or set(images) - CAMERA_NAMES or len(set(top)) != len(top) or len(set(images.values())) != len(images):
        raise ValueError("请明确填写实际相机映射，模型字段不得冲突")
    if settings["scheme"] not in {"ws", "wss"} or not settings["host"] or not positive_integer(settings["port"]):
        raise ValueError("OpenPI 服务连接配置无效")


async def run(config):
    mode = config["navigation_mode"]
    if mode == "mock":
        navigation = MockNavigation(config["navigation"])
    elif mode == "manual":
        navigation = ManualNavigation()
    else:
        navigation = load_external_navigation(config["navigation"])
    if config["hardware_mode"] == "mock":
        hardware = MockRobot(config["mock"])
        vla = MockVLA(config["mock"])
    else:
        hardware = load_real_robot(config["hardware"])
        vla = OpenPIClient(config["vla"])
    client = ServerClient(config)
    executor = ActionExecutor(config["vla"])
    engine = TaskEngine(config, navigation, hardware, vla, executor, client.live)

    components = [asyncio.create_task(coro) for coro in (engine.run(), client.run(engine), engine.preview_loop())]
    try:
        await asyncio.gather(*components)
    finally:
        for component in components:
            component.cancel()
        await asyncio.gather(*components, return_exceptions=True)


def main():
    parser = argparse.ArgumentParser(description="启动零售机器人任务执行器")
    parser.add_argument("--config", type=Path, default=ROOT / "config.yaml")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    logging.getLogger("httpx").setLevel(logging.WARNING)
    try:
        config = prepare_config(yaml.safe_load(args.config.read_text(encoding="utf-8")))
        logging.info("工控机连接 %s，导航 %s，硬件 %s，VLA %s",
                     config["server_url"], config["navigation_mode"], config["hardware_mode"], config["vla_mode"])
        asyncio.run(run(config))
    except KeyboardInterrupt:
        logging.info("工控机进程已退出")
    except (ValueError, KeyError, OSError, ImportError, TypeError, RuntimeError) as exc:
        parser.exit(1, f"工控机启动或运行失败：{exc}\n")


if __name__ == "__main__":
    main()
