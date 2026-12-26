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

    async def run(self, engine):
        url = self.config["server_url"].rstrip("/") + "/api/robot/sync"
        headers = {"X-Robot-Token": self.config["robot_token"]}
        async with httpx.AsyncClient(headers=headers, trust_env=False) as client:
            failed = False
            while True:
                started = monotonic()
                try:
                    response = await asyncio.wait_for(
                        client.post(url, json=engine.packet()),
                        timeout=self.config["request_timeout_seconds"],
                    )
                    response.raise_for_status()
                    reply = response.json()
                    if not isinstance(reply, dict) or reply.get("protocol_version") != PROTOCOL_VERSION:
                        raise ValueError("服务器协议版本不匹配，请同时更新两个项目")
                    if type(reply.get("accepted")) is not bool or not isinstance(reply.get("controls"), list):
                        raise ValueError("服务器响应格式无效")
                    if reply["accepted"]:
                        self.deadline = started + self.config["lease_seconds"]
                    else:
                        self.deadline = 0.0
                    engine.receive(reply)
                except (httpx.HTTPError, asyncio.TimeoutError, ValueError, KeyError) as exc:
                    self.deadline = 0.0
                    engine.peer_compatible = False
                    engine.connection_failed()
                    if not failed:
                        logger.warning("零售服务器通信中断：%s", exc)
                    failed = True
                else:
                    if failed:
                        logger.info("零售服务器通信已恢复")
                    failed = False
                await asyncio.sleep(self.config["poll_seconds"])
