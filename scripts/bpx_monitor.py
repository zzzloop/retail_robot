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


def monitor(buffer, config, infer_once):
    import rospy

    endpoint = config["server_url"].rstrip("/") + "/api/robot/sync"
    headers = {"Content-Type": "application/json"}
    if config.get("robot_auth", "token") == "token":
        token = os.getenv("RETAIL_ROBOT_TOKEN") or config.get("robot_token")
        if token:
            headers["X-Robot-Token"] = token
    opener = build_opener(ProxyHandler({}))
    packet = {"worker_id": uuid.uuid4().hex, "protocol_version": 2,
              "navigation_mode": "mock", "simulation": True, "available": False}
    progress = {"text": "等待推理" if infer_once else "相机预览"}

    def verify():
        try:
            report = infer_once(buffer.read)
            print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
            progress["text"] = f"推理通过 · 30×23 · {report['inference_ms']} ms"
        except Exception as exc:
            progress["text"] = f"推理失败 · {exc}"
            print(progress["text"], flush=True)

    worker = threading.Thread(target=verify, daemon=True) if infer_once else None
    if worker:
        worker.start()
    last_preview = -float("inf")
    last_error = None
    online = False
    try:
        while not rospy.is_shutdown():
            now = time.monotonic()
            payload = dict(packet, detail="BPX 只读 · " + progress["text"])
            if now - last_preview >= 1.2:
                try:
                    payload["previews"] = encode_previews(buffer.read())
                except (RuntimeError, ValueError) as exc:
                    payload.update(previews={}, detail=f"BPX 只读 · {exc}")
            request = Request(endpoint, data=json.dumps(payload).encode("utf-8"), headers=headers, method="POST")
            try:
                with opener.open(request, timeout=1) as response:
                    reply = json.load(response)
                if reply.get("protocol_version") != 2 or not reply.get("accepted") or reply.get("assignment"):
                    raise RuntimeError("零售服务器拒绝只读工控机状态")
            except (OSError, ValueError, RuntimeError) as exc:
                if str(exc) != last_error:
                    print(f"预览上报失败：{exc}。请确认当前没有其他零售工控机进程。", flush=True)
                last_error = str(exc)
                online = False
            else:
                last_error = None
                if "previews" in payload:
                    last_preview = now
                if not online:
                    print(f"BPX 只读监看已连入 {endpoint}，在零售管理页查看", flush=True)
                online = True
            time.sleep(0.35)
    finally:
        # The BPX socket is closed by check_bpx after the single request finishes or times out.
        if worker:
            worker.join()
