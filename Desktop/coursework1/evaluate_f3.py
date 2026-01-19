#!/usr/bin/env python3
"""
Evaluate F3 (or F-beta) for coursework AKI predictions.

Task-sheet alignment:
- The model writes aki.csv for whatever input you run it on.
- Only files that *contain a ground-truth 'aki' column* can be scored (e.g. training.csv).
- test.csv in the real harness does NOT contain 'aki', so you cannot compute F3 on it locally.
"""

import argparse
import csv
from typing import List


def yn_to_int(text_value: str) -> int:
    s = (text_value or "").strip().lower()
    if s == "y":
        return 1
    if s == "n":
        return 0
    raise ValueError(f"Expected 'y' or 'n' but got: {text_value!r}")


def read_aki_column(path: str) -> List[int]:
    with open(path, newline="") as f:
        reader = csv.DictReader(f)

        # Task sheet: truth file must have an 'aki' column with y/n
        if not reader.fieldnames:
            raise SystemExit(f"{path}: missing header row")
        if "aki" not in reader.fieldnames:
            raise SystemExit(
                f"{path}: missing 'aki' column (cannot score this file). "
                f"Use a labelled CSV like training.csv as --truth."
            )

        out: List[int] = []
        for i, row in enumerate(reader, start=1):
            try:
                out.append(yn_to_int(row.get("aki", "")))
            except ValueError as e:
                raise SystemExit(f"{path}: bad aki value at data row {i}: {e}") from e

    return out


def fbeta(tp: int, fp: int, fn: int, beta: float) -> float:
    # Matches sklearn zero_division=0 behaviour.
    precision = tp / (tp + fp) if (tp + fp) > 0 else 0.0
    recall = tp / (tp + fn) if (tp + fn) > 0 else 0.0

    beta2 = beta * beta
    denom = beta2 * precision + recall
    if denom == 0.0:
        return 0.0
    return (1.0 + beta2) * precision * recall / denom


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--truth",
        default="training.csv",
        help="Labelled CSV with ground-truth aki column (usually training.csv).",
    )
    parser.add_argument(
        "--pred",
        default="aki.csv",
        help="Predictions CSV with an aki column (y/n).",
    )
    parser.add_argument(
        "--beta",
        type=float,
        default=3.0,
        help="Beta for F-beta score (default 3.0 => F3).",
    )
    args = parser.parse_args()

    y_true = read_aki_column(args.truth)
    y_pred = read_aki_column(args.pred)

    if len(y_true) != len(y_pred):
        raise SystemExit(f"Row count mismatch: truth={len(y_true)} pred={len(y_pred)}")

    tp = fp = fn = tn = 0
    for t, p in zip(y_true, y_pred):
        if t == 1 and p == 1:
            tp += 1
        elif t == 0 and p == 1:
            fp += 1
        elif t == 1 and p == 0:
            fn += 1
        else:
            tn += 1

    score = fbeta(tp, fp, fn, beta=args.beta)
    precision = tp / (tp + fp) if (tp + fp) > 0 else 0.0
    recall = tp / (tp + fn) if (tp + fn) > 0 else 0.0

    print(f"F{args.beta:g} score: {score:.6f}")
    print(f"Total rows: {len(y_true)}")
    print(f"TP={tp} FP={fp} FN={fn} TN={tn}")
    print(f"Precision: {precision:.6f}")
    print(f"Recall:    {recall:.6f}")


if __name__ == "__main__":
    main()
