from datetime import datetime
from typing import Dict, List, Optional, Tuple

from .types import Measurements


def safe_float(x: str) -> Optional[float]:
    """parsing float safely.Returns None for empty/invalid data."""
    t = (x or "").strip()
    if t == "":
        return None
    try:
        return float(t)
    except ValueError:
        return None
def safe_dt(x: str) -> Optional[datetime]:
    """parse ISO datetime safely.Returns None for empty/invalid data."""
    t = (x or "").strip()
    if t == "":
        return None
    try:
        return datetime.fromisoformat(t)
    except ValueError:
        return None


def sex_to_num(sex: str) -> float:
    """
    mapping sex to a numeric value. keep unknown as -1.0. 
    """
    s = (sex or "").strip().lower()
    if s == "m":
        return 1.0
    if s == "f":
        return 0.0
    return -1.0
def parse_measurements(row: Dict[str, str]) -> Measurements:
    """
    Creatinine history is represented as indexed: creatinine_date_k, creatinine_result_k 
    some entries may be missing or malformed, keep only valid pairs.
    """
    pairs: List[Tuple[datetime, float]] = []

    for col, val in row.items():
        if not col.startswith("creatinine_date_"):
            continue

        idx = col.split("_")[-1]
        dt = safe_dt(val)
        cr = safe_float(row.get(f"creatinine_result_{idx}", ""))

        if dt is None or cr is None:
            continue

        pairs.append((dt, cr))

    pairs.sort(key=lambda tv: tv[0])
    times = [t for t, _ in pairs]
    values = [float(v) for _, v in pairs]
    return Measurements(times=times, values=values)
