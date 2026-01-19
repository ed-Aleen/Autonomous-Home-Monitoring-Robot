import numpy as np
from sklearn.metrics import fbeta_score


def choose_threshold_f3(y_true: np.ndarray, proba: np.ndarray, nhs_flag: np.ndarray) -> float:
    """
    Pick the probability threshold that maximises F3 on a validation split.

    """
    best_thr = 0.5
    best_f3 = -1.0

    for thr in np.linspace(0.01, 0.99, 99):
        yhat = ((proba >= thr) | (nhs_flag == 1)).astype(int)
        f3 = fbeta_score(y_true, yhat, beta=3, zero_division=0)
        if f3 > best_f3:
            best_f3 = f3
            best_thr = float(thr)

    return best_thr
