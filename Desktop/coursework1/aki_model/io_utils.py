import csv
from typing import Dict, List, Sequence, Tuple


def read_csv_rows(path: str) -> Tuple[List[Dict[str, str]], List[str]]:
    """
    read a CSV into a list of dict rows.
    
    """
    with open(path, "r", newline="") as f:
        dr = csv.DictReader(f)
        rows = list(dr)
        headers = dr.fieldnames or []
        return rows, headers


def write_predictions(path: str, preds: Sequence[str]) -> None:
    """
    Write predictions in the format: header: aki values: y / n (one per line)
    """
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(("aki",))
        for p in preds:
            # fail fast if something upstream returns garbage.
            if p not in ("y", "n"):
                raise SystemExit(f"Invalid prediction value {p!r}; must be 'y' or 'n'")
            w.writerow((p,))
