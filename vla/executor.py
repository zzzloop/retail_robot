import asyncio
from collections import deque
from math import isfinite
from numbers import Real
from time import monotonic
from uuid import uuid4


class ActionExecutor:
    def __init__(self, config):
        self.dim = config["action_dim"]
        self.horizon = config["action_horizon"]
        self.steps = config["execute_steps"]
        self.period = 1.0 / config["control_hz"]
        self.max_age = config["action_max_age_seconds"]
        self.session_id = None
        self.pending = deque()
        self.expires_at = 0.0
        self.next_at = 0.0

    def begin(self):
        self.stop()
        self.session_id = uuid4().hex
        return self.session_id

    def stop(self):
        self.session_id = None
        self.pending.clear()
        self.expires_at = self.next_at = 0.0

    def load(self, session_id, actions, observation_time):
        self._require_session(session_id)
        if observation_time + self.max_age <= monotonic():
            raise RuntimeError("拒绝过期动作块")
        if hasattr(actions, "tolist"):
            actions = actions.tolist()
        if not isinstance(actions, (list, tuple)) or len(actions) != self.horizon:
            raise ValueError("动作块长度与 action_horizon 不一致")
        for action in actions:
            if not isinstance(action, (list, tuple)) or len(action) != self.dim:
                raise ValueError("动作维度与 action_dim 不一致")
            if any(isinstance(v, bool) or not isinstance(v, Real) or not isfinite(v) for v in action):
                raise ValueError("动作包含无效数值")
        self.pending = deque(tuple(float(v) for v in a) for a in actions[:self.steps])
        self.expires_at = observation_time + self.max_age

    async def wait_for_step(self):
        remaining = self.next_at - monotonic()
        while remaining > 0:
            # Timer scheduling can wake slightly early on Windows.
            await asyncio.sleep(max(remaining, 0.001))
            remaining = self.next_at - monotonic()

    def pop(self, session_id):
        self._require_session(session_id)
        now = monotonic()
        if now >= self.expires_at:
            self.pending.clear()
            raise RuntimeError("剩余动作已过期")
        if now < self.next_at:
            raise RuntimeError("动作频率超过配置上限")
        self.next_at = now + self.period
        return self.pending.popleft()

    def _require_session(self, session_id):
        if session_id is None or self.session_id != session_id:
            raise RuntimeError("拒绝无效或已停止的 VLA 会话")
