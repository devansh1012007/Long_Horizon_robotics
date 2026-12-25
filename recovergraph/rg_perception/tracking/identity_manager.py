"""Stable identity allocation (platform spec §5.5).

Object IDs must remain stable across frames where possible; retired IDs
are remembered so an object reappearing after occlusion can regain its
identity instead of double-counting.
"""
from __future__ import annotations


class IdentityManager:
    """Allocates stable per-class IDs (red_cube_1, red_cube_2, ...)."""

    def __init__(self):
        self._counters: dict[str, int] = {}
        self._retired: dict[str, object] = {}

    def next_id(self, class_name: str) -> str:
        self._counters[class_name] = self._counters.get(class_name, 0) + 1
        return f"{class_name}_{self._counters[class_name]}"

    def retire(self, track_id: str, track) -> None:
        self._retired[track_id] = track

    def reclaim(self, track_id: str):
        return self._retired.pop(track_id, None)

    def reset(self) -> None:
        self._counters.clear()
        self._retired.clear()
