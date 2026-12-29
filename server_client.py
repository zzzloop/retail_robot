import asyncio
import logging
from time import monotonic

import httpx


logger = logging.getLogger(__name__)
PROTOCOL_VERSION = 2


class ServerClient:
    def __init__(self, config):
        self.config = config
        self.deadline = 0.0

    def live(self):
        return monotonic() < self.deadline

    async def _sync(self, client, url, engine):
        started = monotonic()
        timeout = self.config["request_timeout_seconds"]
        try:
            response = await asyncio.wait_for(client.post(url, json=engine.packet()), timeout=timeout)
        except asyncio.TimeoutError as exc:
            raise TimeoutError(f"请求 {url} 超过 {timeout:g} 秒") from exc
        response.raise_for_status()
        reply = response.json()
        if not isinstance(reply, dict) or reply.get("protocol_version") != PROTOCOL_VERSION:
            raise ValueError("服务器协议版本不匹配，请同时更新两个项目")
        if type(reply.get("accepted")) is not bool or not isinstance(reply.get("controls"), list):
            raise ValueError("服务器响应格式无效")
        now = monotonic()
        if self.deadline and now >= self.deadline:
            # A late reply cannot silently revive an expired motion permit.
            engine.connection_failed()
        if now >= started + timeout:
            raise TimeoutError("收到过期的同步响应")
        self.deadline = started + self.config["lease_seconds"] if reply["accepted"] else 0.0
        engine.receive(reply)
        if not reply["accepted"]:
            raise ValueError("服务器拒绝当前任务状态，正在核对任务归属")

    async def run(self, engine):
        url = self.config["server_url"].rstrip("/") + "/api/robot/sync"
        token = self.config.get("robot_token")
        headers = {"X-Robot-Token": token} if token else {}
        async with httpx.AsyncClient(headers=headers, trust_env=False) as client:
            failures = 0
            last_success = monotonic()
            while True:
                delay = self.config["poll_seconds"]
                try:
                    await self._sync(client, url, engine)
                except (httpx.HTTPError, TimeoutError, ValueError, KeyError) as exc:
                    self.deadline = 0.0
                    engine.peer_compatible = False
                    engine.connection_failed()
                    failures += 1
                    if failures == 1 or failures % 15 == 0:
                        logger.warning("同步中断，连续失败 %d 次，%s: %s", failures, type(exc).__name__, exc)
                    delay = min(1.0, delay * 2 ** min(failures - 1, 2))
                else:
                    now = monotonic()
                    if failures:
                        logger.info("同步恢复，距上次成功 %.2f 秒，重试 %d 次", now - last_success, failures)
                    failures = 0
                    last_success = now
                await asyncio.sleep(delay)
