"""Validation shared by BPX runtime prompt control paths."""

from __future__ import annotations

from typing import Any


MAX_PROMPT_CHARS = 256


def normalize_prompt(value: Any) -> str:
    """Return a compact single-line prompt or reject an unsafe/invalid value."""
    if not isinstance(value, str):
        raise ValueError("prompt must be a string")
    prompt = " ".join(value.split())
    if not prompt:
        raise ValueError("prompt must not be empty")
    if len(prompt) > MAX_PROMPT_CHARS:
        raise ValueError("prompt must not exceed {} characters".format(MAX_PROMPT_CHARS))
    return prompt
