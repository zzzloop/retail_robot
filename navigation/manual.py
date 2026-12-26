import asyncio

from .base import NavigationAdapter


class ManualNavigation(NavigationAdapter):
    operator_required = True

    def __init__(self):
        self.target = None
        self.state = "idle"
        self.arrived = None

    async def navigate_to(self, station_id):
        self.target, self.state = station_id, "waiting_operator"
        self.arrived = asyncio.Event()
        await self.arrived.wait()
        if self.state != "arrived":
            raise RuntimeError("人工导航已取消")

    def get_status(self):
        return {"state": self.state, "station_id": self.target}

    def confirm_arrival(self, station_id):
        if self.state != "waiting_operator" or station_id != self.target:
            return False
        self.state = "arrived"
        self.arrived.set()
        return True

    async def cancel(self):
        if self.state == "waiting_operator":
            self.state = "cancelled"
            self.arrived.set()
