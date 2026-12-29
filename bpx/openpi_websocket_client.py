"""Small, Python-3.8-compatible client for OpenPI's MessagePack protocol."""

from __future__ import annotations

import functools
import time
import zlib
from typing import Any, Dict, Optional

import msgpack
import numpy as np
import websockets.sync.client
from websockets.protocol import State


def _pack_array(obj: Any) -> Any:
    if isinstance(obj, (np.ndarray, np.generic)) and obj.dtype.kind in ("V", "O", "c"):
        raise ValueError("Unsupported numpy dtype: {}".format(obj.dtype))
    if isinstance(obj, np.ndarray):
        return {
            b"__ndarray__": True,
            b"data": obj.tobytes(),
            b"dtype": obj.dtype.str,
            b"shape": obj.shape,
        }
    if isinstance(obj, np.generic):
        return {
            b"__npgeneric__": True,
            b"data": obj.item(),
            b"dtype": obj.dtype.str,
        }
    return obj


def _unpack_array(obj: Dict[bytes, Any]) -> Any:
    if b"__ndarray__" in obj:
        return np.ndarray(buffer=obj[b"data"], dtype=np.dtype(obj[b"dtype"]), shape=obj[b"shape"])
    if b"__npgeneric__" in obj:
        return np.dtype(obj[b"dtype"]).type(obj[b"data"])
    return obj


Packer = functools.partial(msgpack.Packer, default=_pack_array)
unpackb = functools.partial(msgpack.unpackb, object_hook=_unpack_array)


def _encode_request(payload, capabilities):
    """Lossless, negotiated wire envelope; legacy servers still get raw msgpack."""
    if capabilities.get("request_compression") != "zlib-v1":
        return payload
    compressed = b"BPXZ1" + zlib.compress(payload, level=1)
    return compressed if len(compressed) < len(payload) else payload


class OpenPiWebsocketClient:
    """One persistent OpenPI WebSocket connection with explicit timeouts."""

    def __init__(
        self,
        host: str,
        port: int,
        connect_timeout_sec: float,
        inference_timeout_sec: float,
    ) -> None:
        self._uri = host if host.startswith(("ws://", "wss://")) else "ws://{}:{}".format(host, port)
        self._connect_timeout_sec = float(connect_timeout_sec)
        self._inference_timeout_sec = float(inference_timeout_sec)
        self._packer = Packer()
        self._connection = None
        self.metadata: Dict[str, Any] = {}

    @property
    def connected(self) -> bool:
        connection = self._connection
        return connection is not None and connection.protocol.state is State.OPEN

    def connect(self) -> Dict[str, Any]:
        self.close()
        connection = websockets.sync.client.connect(
            self._uri,
            compression=None,
            max_size=None,
            open_timeout=self._connect_timeout_sec,
            close_timeout=1.0,
        )
        try:
            metadata_frame = connection.recv(timeout=self._connect_timeout_sec)
            if isinstance(metadata_frame, str):
                raise RuntimeError("OpenPI server returned text instead of binary metadata: {}".format(metadata_frame))
            metadata = unpackb(metadata_frame)
            if not isinstance(metadata, dict):
                raise RuntimeError("OpenPI metadata must be a dictionary")
        except Exception:
            connection.close()
            raise
        self.metadata = metadata
        self._connection = connection
        return dict(metadata)

    def infer(self, observation: Dict[str, Any]) -> Dict[str, Any]:
        if self._connection is None:
            raise RuntimeError("OpenPI client is not connected")

        pack_started = time.monotonic()
        request = self._packer.pack(observation)
        pack_finished = time.monotonic()
        uncompressed_bytes = len(request)
        compression_started = time.monotonic()
        request = _encode_request(request, self.metadata)
        compression_finished = time.monotonic()

        send_started = time.monotonic()
        self._connection.send(request)
        send_finished = time.monotonic()

        receive_started = time.monotonic()
        response = self._connection.recv(timeout=self._inference_timeout_sec)
        receive_finished = time.monotonic()
        if isinstance(response, str):
            raise RuntimeError("OpenPI inference error:\n{}".format(response))

        unpack_started = time.monotonic()
        result = unpackb(response)
        unpack_finished = time.monotonic()
        if not isinstance(result, dict):
            raise RuntimeError("OpenPI inference response must be a dictionary")

        server_timing = result.get("server_timing", {})
        if not isinstance(server_timing, dict):
            server_timing = {}
        server_pre_response_ms = server_timing.get("pre_response_ms")
        if not isinstance(server_pre_response_ms, (int, float)) or not np.isfinite(server_pre_response_ms):
            server_pre_response_ms = server_timing.get("infer_ms", 0.0)
        if not isinstance(server_pre_response_ms, (int, float)) or not np.isfinite(server_pre_response_ms):
            server_pre_response_ms = 0.0

        wire_round_trip_ms = (receive_finished - send_started) * 1000.0
        # Exact one-way latency cannot be recovered from two unsynchronised
        # machines. Subtract current server processing from the measured wire
        # round trip and expose a clearly-labelled symmetric estimate for each
        # direction, while retaining the exact residual for diagnosis.
        transport_residual_ms = max(0.0, wire_round_trip_ms - float(server_pre_response_ms))
        one_way_estimate_ms = transport_residual_ms / 2.0
        result["client_timing"] = {
            "end_to_end_ms": (unpack_finished - pack_started) * 1000.0,
            "request_pack_ms": (pack_finished - pack_started) * 1000.0,
            "request_compression_ms": (compression_finished - compression_started) * 1000.0,
            "request_uncompressed_bytes": uncompressed_bytes,
            "socket_send_ms": (send_finished - send_started) * 1000.0,
            "response_wait_ms": (receive_finished - receive_started) * 1000.0,
            "response_unpack_ms": (unpack_finished - unpack_started) * 1000.0,
            "wire_round_trip_ms": wire_round_trip_ms,
            "transport_residual_ms": transport_residual_ms,
            "uplink_estimate_ms": one_way_estimate_ms,
            "downlink_estimate_ms": one_way_estimate_ms,
            "request_bytes": len(request),
            "response_bytes": len(response),
        }
        return result

    def close(self) -> None:
        connection = self._connection
        self._connection = None
        self.metadata = {}
        if connection is not None:
            try:
                connection.close()
            except Exception:
                pass
