import asyncio

from .base import NavigationAdapter


class MockNavigation(NavigationAdapter):
    def __init__(self, config):
        self.seconds = config["move_seconds"]
        self.fail_at = set(config["fail_at"])
        self.state = "idle"
        self.target = None
        self.stop = None

    async def navigate_to(self, station_id):
        self.target, self.state = station_id, "moving"
        self.stop = asyncio.Event()
        try:
            await asyncio.wait_for(self.stop.wait(), timeout=self.seconds)
        except asyncio.TimeoutError:
            if station_id in self.fail_at:
                self.state = "failed"
                raise RuntimeError(f"模拟导航失败：{station_id}") from None
        else:
            self.state = "cancelled"
            raise RuntimeError("模拟导航已取消")
        self.state = "arrived"

    def get_status(self):
        return {"state": self.state, "station_id": self.target}

    async def cancel(self):
        if self.state == "moving":
            self.state = "cancelled"
            self.stop.set()
