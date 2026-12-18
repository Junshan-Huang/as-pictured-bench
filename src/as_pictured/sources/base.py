from dataclasses import dataclass, field
from pathlib import Path
from typing import Protocol


@dataclass
class Task:
    """One benchmark episode: a start layout and the goal layout it must reach."""
    task_id: str               # e.g. "oi_0123"
    source: str                # branch name, e.g. "organizeit"
    directory: Path            # holds messy.json (start) and tidy.json (goal)
    meta: dict = field(default_factory=dict)   # scenario, activity, n_objects, ...


class Source(Protocol):
    name: str
    def tasks(self, split: str) -> list[Task]: ...
    def task(self, task_id: str) -> Task: ...
