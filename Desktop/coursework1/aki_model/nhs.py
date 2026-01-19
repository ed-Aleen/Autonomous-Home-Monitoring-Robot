from datetime import timedelta
from statistics import median
from typing import Optional

from .types import Measurements


def nhs_aki_stage(meas: Measurements, age: Optional[float]) -> int:
    """
    Determine NHS AKI stage using creatinine-only rules.

    This is the “baseline” clinical-style heuristic:
      Stage 1: ratio >= 1.5 OR +26 within 48h
      Stage 2: ratio >= 2.0
      Stage 3: ratio >= 3.0 OR (creat >= 354 AND ratio >= 1.5)

    Returns: 0 (none) or 1/2/3.
    """
    if meas.n < 2 or meas.last_time is None or meas.last_value is None:
        return 0

    current_t = meas.last_time
    current_v = meas.last_value

    # only compare against measurements strictly before the last one.
    prev = [(t, v) for t, v in zip(meas.times, meas.values) if t < current_t]
    if not prev:
        return 0

    # “recent week”: 0–7 days before current.
    last_7d = [(t, v) for t, v in prev if current_t - t <= timedelta(days=7)]
    rv1 = min((v for _, v in last_7d), default=None)  # min in last 7 days

    # “baseline”: 8–365 days before current.
    d8_365 = [(t, v) for t, v in prev if timedelta(days=8) <= (current_t - t) <= timedelta(days=365)]
    rv2 = float(median([v for _, v in d8_365])) if d8_365 else None  # median baseline

    # pick the strongest ratio signal which can be formed.
    ratios = []
    if rv1 is not None and rv1 > 0:
        ratios.append(current_v / rv1)
    if rv2 is not None and rv2 > 0:
        ratios.append(current_v / rv2)
    r = max(ratios) if ratios else 0.0

    # --- staging thresholds ---
    stage = 0
    if r >= 3.0:
        
        stage = 3
    elif r >= 2.0:
        
        stage = 2
        
    elif r >= 1.5:
        
        
        stage = 1
        
    else:
        # absolute rise criterion: +26 within 48 hours.
        prev_48h = [(t, v) for t, v in prev if current_t - t <= timedelta(hours=48)]
        if prev_48h:
            lowest_48h = min(v for _, v in prev_48h)
            if (current_v - lowest_48h) >= 26.0:
                stage = 1

    if stage < 3 and current_v > 354.0 and r >= 1.5:
        stage = 3

    return stage
