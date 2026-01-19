import logging
from typing import Dict, List, Tuple

import numpy as np
from sklearn.ensemble import ExtraTreesClassifier
from sklearn.metrics import fbeta_score
from sklearn.model_selection import train_test_split

from .features import extract_features_and_nhs_flag
from .io_utils import read_csv_rows
from .threshold import choose_threshold_f3


def train(train_path: str, seed: int, validate: bool) -> Tuple[ExtraTreesClassifier, float]:
    """
    Train the ExtraTrees model and choose a threshold tuned for F3.
    keep the training pipeline intentionally lightweight:
    1. build feature matrix
    2. single stratified split for validation thresholding
    3. retrain on all data once the threshold is chosen
    """
    rows, _ = read_csv_rows(train_path)

    X_list: List[np.ndarray] = []
    y_list: List[int] = []
    nhs_list: List[int] = []

    for r in rows:
        aki = (r.get("aki", "") or "").strip().lower()
        # skiping rows without valid labels in case of messy inputs
        if aki not in ("y", "n"):
            continue

        feat, nhs = extract_features_and_nhs_flag(r)
        X_list.append(feat)
        y_list.append(1 if aki == "y" else 0)
        nhs_list.append(nhs)

    if not X_list:
        raise SystemExit("No usable training rows found (missing/invalid aki labels).")

    X = np.vstack(X_list)
    y = np.array(y_list, dtype=int)
    nhs_flag = np.array(nhs_list, dtype=int)

    # Hold-out split used only to tune the probability threshold.
    X_tr, X_va, y_tr, y_va, nhs_tr, nhs_va = train_test_split(
        X, y, nhs_flag,
        test_size=0.2,
        random_state=seed,
        stratify=y,
    )

    # ExtraTrees tends to work well out-of-the-box on tabular features.
    clf = ExtraTreesClassifier(
        n_estimators=300,
        random_state=seed,
        n_jobs=-1,
        min_samples_leaf=2,
        class_weight={0: 1.0, 1: 3.0}, 
    )

    logging.info("Training model...")
    clf.fit(X_tr, y_tr)

    # Threshold is tuned against validation using the same OR-with-NHS rule.
    va_proba = clf.predict_proba(X_va)[:, 1]
    thr = choose_threshold_f3(y_va, va_proba, nhs_va)

    if validate:
        yhat_va = ((va_proba >= thr) | (nhs_va == 1)).astype(int)
        f3 = fbeta_score(y_va, yhat_va, beta=3, zero_division=0)
        logging.info("Validation F3 (beta=3): %.5f", f3)

    # refit on the full training set once hyperparams/threshold are fixed.
    clf.fit(X, y)
    logging.info("Training complete")
    return clf, thr


def predict(clf: ExtraTreesClassifier, threshold: float, rows: List[Dict[str, str]]) -> List[str]:
    """
    Produce y/n predictions.
    Final decision rule matches training-time threshold tuning:
    pred = (model_proba >= threshold) OR (nhs_flag == 1)
    """
    X_list: List[np.ndarray] = []
    nhs_list: List[int] = []

    for r in rows:
        feat, nhs = extract_features_and_nhs_flag(r)
        X_list.append(feat)
        nhs_list.append(nhs)

    X = np.vstack(X_list)
    nhs_flag = np.array(nhs_list, dtype=int)

    proba = clf.predict_proba(X)[:, 1]
    yhat = (proba >= threshold) | (nhs_flag == 1)

    return ["y" if b else "n" for b in yhat]
