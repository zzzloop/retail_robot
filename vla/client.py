import os


ARMS = ("left", "right")
TARGETS = {
    "chips_red": "a red can of potato chips",
    "chips_blue": "a blue can of potato chips",
    "chips_green": "a green can of potato chips",
    "chips_yellow": "a yellow can of potato chips",
    "water_soluble_c100": "a Water-Soluble C100 drink",
    "vitamin_drink": "a vitamin drink",
}
PROMPTS = {product: {arm: f"Pick up {target} with your {arm} arm." for arm in ARMS}
           for product, target in TARGETS.items()}
PLACE_PROMPTS = {arm: f"Place the object held in your {arm} gripper on the table." for arm in ARMS}


def validate_prompt(product_id, arm, prompt):
    if product_id not in PROMPTS or arm not in ARMS or PROMPTS[product_id][arm] != prompt:
        raise ValueError("商品、执行手臂和固定 π0.5 指令不匹配")
    return prompt


class OpenPIClient:
    """Use OpenPI's existing WebSocket protocol with an interruptible async client."""

    def __init__(self, config):
        try:
            import numpy as np
            from openpi_client import msgpack_numpy
            from websockets.asyncio.client import connect
        except ImportError as exc:
            raise RuntimeError("OpenPI 模式需在工控机安装 openpi-client、numpy 和 websockets>=14") from exc
        self.np = np
        self.codec = msgpack_numpy
        self.packer = msgpack_numpy.Packer()
        self.connect = connect
        self.config = config
        self.ws = None

    def _observation(self, feedback, prompt):
        np = self.np
        fields = self.config["fields"]
        state = np.asarray(feedback.model_state, dtype=np.float32)
        if state.shape != (self.config["state_dim"],) or not np.isfinite(state).all():
            raise ValueError("真实模型状态维度或数值无效")
        observation = {fields["state"]: state, fields["prompt"]: prompt}
        images = {}
        for logical_name, model_name in fields["cameras"].items():
            if logical_name not in feedback.images:
                raise ValueError(f"缺少模型相机帧：{logical_name}")
            frame = np.asarray(feedback.images[logical_name])
            if frame.dtype != np.uint8 or frame.ndim != 3 or not frame.size:
                raise ValueError(f"模型相机帧类型或维度无效：{logical_name}")
            images[model_name] = frame
        if fields.get("image_container"):
            observation[fields["image_container"]] = images
        else:
            observation.update(images)
        return observation

    async def infer(self, product_id, arm, prompt, feedback, on_sent):
        prompt = validate_prompt(product_id, arm, prompt)
        observation = self._observation(feedback, prompt)
        if self.ws is None:
            api_key = os.getenv(self.config["api_key_env"])
            headers = {"Authorization": f"Api-Key {api_key}"} if api_key else None
            uri = f"{self.config['scheme']}://{self.config['host']}:{self.config['port']}"
            self.ws = await self.connect(
                uri, additional_headers=headers, compression=None, open_timeout=3,
                close_timeout=0.25, max_size=8 * 1024 * 1024,
            )
            metadata = await self.ws.recv()
            if not isinstance(metadata, bytes) or not isinstance(self.codec.unpackb(metadata), dict):
                raise RuntimeError("OpenPI 服务未返回有效元数据")
        await self.ws.send(self.packer.pack(observation))
        on_sent(prompt)
        response = await self.ws.recv()
        if not isinstance(response, bytes):
            raise RuntimeError(f"OpenPI 服务返回错误：{response[:250]}")
        result = self.codec.unpackb(response)
        return result[self.config["fields"]["actions"]]

    async def close(self):
        if self.ws is not None:
            ws, self.ws = self.ws, None
            await ws.close()
