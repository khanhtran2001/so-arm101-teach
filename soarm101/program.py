"""Taught points and simple programs (like a TP program: a list of MOVE J / MOVE L to P[n])."""
from __future__ import annotations

import json
from dataclasses import dataclass, asdict, field
from pathlib import Path


@dataclass
class TeachPoint:
    name: str
    q: list                # 5 joints + gripper (deg / %)
    move: str = "J"        # "J" joint move or "L" linear move to reach this point
    speed: int = 50        # % of max speed
    wait: float = 0.0      # dwell after arriving (s)


@dataclass
class Program:
    name: str = "main"
    points: list = field(default_factory=list)

    def add(self, q, move="J", speed=50) -> TeachPoint:
        n = 1 + max([int(p.name[2:-1]) for p in self.points if p.name.startswith("P[")] or [0])
        p = TeachPoint(f"P[{n}]", [round(v, 3) for v in q], move, speed)
        self.points.append(p)
        return p

    def to_dict(self):
        return {"name": self.name, "points": [asdict(p) for p in self.points]}

    @classmethod
    def from_dict(cls, d):
        return cls(d.get("name", "main"), [TeachPoint(**p) for p in d.get("points", [])])

    def save(self, path):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(self.to_dict(), indent=2))

    @classmethod
    def load(cls, path):
        return cls.from_dict(json.loads(Path(path).read_text()))
