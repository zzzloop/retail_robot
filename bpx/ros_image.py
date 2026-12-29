"""Dependency-free sensor_msgs/Image RGB decoding helpers."""

from __future__ import annotations

from typing import Any, Tuple

import numpy as np


def image_message_to_rgb(message: Any, expected_shape: Tuple[int, int, int]) -> np.ndarray:
    """Decode an uncompressed rgb8/bgr8 ROS image without cv_bridge.

    ``sensor_msgs/Image.step`` may include row padding, so rows are decoded
    using the declared stride before the visible pixels are selected.
    """
    height = int(message.height)
    width = int(message.width)
    if (height, width, 3) != tuple(expected_shape):
        raise ValueError(
            "image shape must be {}, got ({}, {}, 3)".format(expected_shape, height, width)
        )

    encoding = str(message.encoding).lower()
    if encoding not in ("rgb8", "bgr8"):
        raise ValueError("image encoding must be rgb8 or bgr8, got {!r}".format(message.encoding))

    visible_row_bytes = width * 3
    step = int(message.step)
    if step < visible_row_bytes:
        raise ValueError("image step {} is smaller than {} visible bytes".format(step, visible_row_bytes))

    data = np.frombuffer(message.data, dtype=np.uint8)
    expected_bytes = height * step
    if data.size != expected_bytes:
        raise ValueError("image data contains {} bytes, expected {}".format(data.size, expected_bytes))

    image = data.reshape(height, step)[:, :visible_row_bytes].reshape(height, width, 3)
    if encoding == "bgr8":
        image = image[..., ::-1]
    return np.ascontiguousarray(image)
