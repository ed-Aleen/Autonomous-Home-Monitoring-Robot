import math
from datetime import timedelta
from statistics import median
from typing import Dict, Tuple

import numpy as np

from .nhs import nhs_aki_stage
from .parsing import parse_measurements, safe_float, sex_to_num


def extract_features(row: Dict[str, str]) -> np.ndarray:
    """
    turing each patient row into fixed-length vector.
    """
    age = safe_float(row.get("age", "")) or 0.0
    sex = sex_to_num(row.get("sex", ""))

    meas = parse_measurements(row)

    # if no valid lab results, return a all-zero vector.
    if meas.n == 0 or meas.last_value is None or meas.last_time is None:
        return np.array([
            age, sex, 0.0,            # demographics + count
            0.0, 0.0, 0.0, 0.0,        # current/min/max/median
            0.0, 0.0, 0.0,             # deltas + ratio
            0.0, 0.0, 0.0,             # span + gap + nhs stage
            0.0, 0.0,                  # logs
            0.0, 0.0                   # hard flags
        ], dtype=float)

    # full history as numpy for cheap stats
    vals = np.array(meas.values, dtype=float)
    current_t = meas.last_time
    current_v = float(meas.last_value)

    # basic distribution features
    vmin = float(np.min(vals))
    vmax = float(np.max(vals))
    vmed = float(np.median(vals))

    # ho long this patient has been measured for, and how recent the previous test was.
    span_days = ((meas.last_time - meas.times[0]).total_seconds() / 86400.0) if meas.n >= 2 else 0.0
    gap_hours = ((meas.last_time - meas.times[-2]).total_seconds() / 3600.0) if meas.n >= 2 else 0.0

    # prior measurements only
    prev_pairs = [(t, v) for t, v in zip(meas.times, meas.values) if t < current_t]
    values_48h = [v for t, v in prev_pairs if (current_t - t) <= timedelta(hours=48)]
    values_7d = [v for t, v in prev_pairs if (current_t - t) <= timedelta(days=7)]
    values_8_365 = [v for t, v in prev_pairs if timedelta(days=8) <= (current_t - t) <= timedelta(days=365)]

    # reference values inside each window nah if not exist
    lowest_48h = float(min(values_48h)) if values_48h else float("nan")
    lowest_7d = float(min(values_7d)) if values_7d else float("nan")
    median_8_365 = float(median(values_8_365)) if values_8_365 else float("nan")

    # abslute  changes 0 if we don't have a valid reference
    d48 = current_v - lowest_48h if not math.isnan(lowest_48h) else 0.0
    d7 = current_v - lowest_7d if not math.isnan(lowest_7d) else 0.0

    # ratio relative to recent/baseline references
    r7 = (current_v / lowest_7d) if (not math.isnan(lowest_7d) and lowest_7d > 0) else 0.0
    r365 = (current_v / median_8_365) if (not math.isnan(median_8_365) and median_8_365 > 0) else 0.0
    rmax = max(r7, r365)

    # NHS stage is a strong clinical prior; including it as a feature.
    stage = float(nhs_aki_stage(meas, age))

    # compressing heavy-tailed values, trees don't overreact to extreme labs.
    log_current = math.log1p(max(current_v, 0.0))
    log_ratio = math.log1p(max(rmax, 0.0))

    # A couple of explicit “rule-like” flags help trees learn crisp splits.
    return np.array([
        age,sex,float(meas.n),current_v,vmin,vmax,vmed,d48,d7,rmax,span_days,gap_hours,stage,log_current,log_ratio,float(current_v > 354.0), float(d48 >= 26.0),
    ], dtype=float)


def extract_features_and_nhs_flag(row: Dict[str, str]) -> Tuple[np.ndarray, int]:
    """
    Convenience helper used by both training and prediction.
    Returns: 1.feature vector  2.nhs_flag: 1 if NHS stage >= 1 else 0 (used as an OR in the final decision)
    """
    age = safe_float(row.get("age", "")) or 0.0
    meas = parse_measurements(row)
    stage = nhs_aki_stage(meas, age)
    return extract_features(row), (1 if stage >= 1 else 0)
