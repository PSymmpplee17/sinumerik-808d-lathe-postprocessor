"""Check/validation message."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


@dataclass
class Issue:
    level: str  # error | warning
    code: str
    message: str
    line: Optional[int] = None
