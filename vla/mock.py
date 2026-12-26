import asyncio

from .client import validate_prompt


class MockVLA:
    def __init__(self, config):
        self.config = config

    async def infer(self, product_id, arm, prompt, feedback, on_sent):
        prompt = validate_prompt(product_id, arm, prompt)
        if len(feedback.model_state) != self.config["state_dim"]:
            raise ValueError("模拟状态维度错误")
        on_sent(prompt)
        await asyncio.sleep(self.config["inference_seconds"])
        action = [0.0] * self.config["action_dim"]
        return [action[:] for _ in range(self.config["action_horizon"])]

    async def close(self):
        pass
