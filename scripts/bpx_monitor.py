"""Send read-only ROS camera previews via the existing IPC heartbeat endpoint."""

import base64
import json
import os
import threading
import time
import uuid
from urllib.request import ProxyHandler, Request, build_opener


VIEWS = {"left_eye": "head", "left_wrist": "left_wrist", "right_wrist": "right_wrist"}


def encode_previews(samples):
    import cv2

    previews = {}
    for key, name in VIEWS.items():
        bgr = cv2.resize(samples[key][:, :, ::-1], (320, 180), interpolation=cv2.INTER_AREA)
        ok, jpeg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 65])
        if not ok or jpeg.nbytes > 200_000:
            raise ValueError(f"{key} 预览编码失败")
        previews[name] = base64.b64encode(jpeg.tobytes()).decode("ascii")
    return previews


def monitor(buffer, config, infer_once=None, order_mode=False, orders=None):
    import rospy
    from bpx_orders import InferenceOrders

    endpoint = config["server_url"].rstrip("/") + "/api/robot/sync"
    headers = {"Content-Type": "application/json"}
    if config.get("robot_auth", "token") == "token":
        token = os.getenv("RETAIL_ROBOT_TOKEN") or config.get("robot_token")
        if token:
            headers["X-Robot-Token"] = token
    opener = build_opener(ProxyHandler({}))
    orders = orders or (InferenceOrders(buffer, infer_once, config["operator_timeout_seconds"]) if order_mode else None)
    mode = orders.navigation_mode if orders else "mock"
    packet = {"worker_id": uuid.uuid4().hex, "protocol_version": 2,
              "navigation_mode": mode, "simulation": not orders, "available": False}
    label = "BPX 实机" if mode == "bpx_pick" else "BPX 只读"
    progress = {"text": "等待推理" if infer_once else "相机预览"}

    def verify():
        try:
            report = infer_once(buffer.read)
            print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
            progress["text"] = f"推理通过 · 30×23 · {report['inference_ms']} ms"
        except Exception as exc:
            progress["text"] = f"推理失败 · {exc}"
            print(progress["text"], flush=True)

    def sync(payload):
        timeout = float(config["request_timeout_seconds"])
        request = Request(endpoint, data=json.dumps(payload).encode("utf-8"), headers=headers, method="POST")
        start = time.monotonic()
        with opener.open(request, timeout=timeout) as response:
            reply = json.load(response)
        if not isinstance(reply, dict) or reply.get("protocol_version") != 2 or time.monotonic() - start >= timeout:
            raise RuntimeError("零售服务器响应已过期或协议不兼容")
        return reply

    worker = threading.Thread(target=verify, daemon=True) if infer_once and not orders else None
    if worker:
        worker.start()
    last_preview = -float("inf")
    last_error = None
    online = False
    last_sync = None
    last_detail = ""
    detail_shown_at = -float("inf")
    try:
        while not rospy.is_shutdown():
            now = time.monotonic()
            payload = dict(packet, detail=label + " · " + progress["text"])
            if orders:
                if last_sync is not None and now - last_sync >= config["lease_seconds"]:
                    orders.fail_active("零售订单同步已超时，结束本次任务")
                available, detail = orders.status()
                payload.update(available=available, detail=label + " · " + detail, task=orders.report)
                if mode == "bpx_pick" and detail != last_detail and now - detail_shown_at >= 5:
                    print(f"{label} · {detail}", flush=True)
                    last_detail, detail_shown_at = detail, now
            if now - last_preview >= 1.2:
                try:
                    payload["previews"] = encode_previews(buffer.read())
                except (RuntimeError, ValueError) as exc:
                    payload.update(previews={}, detail=f"{label} · {exc}")
            try:
                reply = sync(payload)
                if orders:
                    if last_sync is not None and time.monotonic() - last_sync >= config["lease_seconds"]:
                        orders.fail_active("零售订单同步已超时，结束本次任务")
                    orders.receive(reply, permit=now + min(1.2, config["lease_seconds"]))
                elif not reply.get("accepted") or reply.get("assignment"):
                    raise RuntimeError("零售服务器拒绝只读工控机状态")
            except (OSError, ValueError, KeyError, RuntimeError) as exc:
                if orders:
                    orders.fail_active("零售订单同步失败，结束本次任务")
                if str(exc) != last_error:
                    print(f"预览上报失败：{exc}。请确认当前没有其他零售工控机进程。", flush=True)
                last_error = str(exc)
                online = False
            else:
                last_sync = now
                last_error = None
                if "previews" in payload:
                    last_preview = now
                if not online:
                    print(f"{label}已连入 {endpoint}，在零售管理页查看", flush=True)
                online = True
            time.sleep(min(0.25, config["poll_seconds"]) if mode == "bpx_pick" else 0.35)
    finally:
        if orders:
            orders.fail_active("工控机已结束当前订单进程", "CANCELLED")
            if orders.report and online:
                try:
                    sync(dict(packet, task=orders.report, detail=label + " · 进程已结束"))
                except (OSError, ValueError, RuntimeError):
                    pass
            orders.close()
        # The BPX socket is closed by check_bpx after the single request finishes or times out.
        if worker:
            worker.join()
