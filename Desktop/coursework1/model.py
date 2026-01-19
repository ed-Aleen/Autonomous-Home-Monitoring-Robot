#!/usr/bin/env python3

import argparse
import csv
import random  
import logging
import math
from dataclasses import dataclass
from datetime import datetime, timedelta
from statistics import median
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from sklearn.ensemble import ExtraTreesClassifier
from sklearn.metrics import fbeta_score
from sklearn.model_selection import train_test_split


# This makes INFO messages show up, and prints only the message (no "INFO:")
logging.basicConfig(level=logging.INFO, format="%(message)s")


@dataclass(frozen=True)
class Measurements:
    times: List[datetime]
    values: List[float]

    @property
    def number_of_measurements(self) -> int:
        return len(self.values)

    # keep backward compatibility because other code uses meas.n
    @property
    def n(self) -> int:
        return len(self.values)

    @property
    def last_time(self) -> Optional[datetime]:
        return self.times[-1] if self.times else None

    @property
    def last_value(self) -> Optional[float]:
        return self.values[-1] if self.values else None


def _safe_float(x: str) -> Optional[float]:
    cleaned_text_value = (x or "").strip()

    if cleaned_text_value == "":
        return None

    try:
        return float(cleaned_text_value)
    except ValueError:
        return None


def _safe_dt(x: str) -> Optional[datetime]:
    cleaned_datetime_text = (x or "").strip()

    if cleaned_datetime_text == "":
        return None

    try:
        return datetime.fromisoformat(cleaned_datetime_text)
    except ValueError:
        return None


def parse_measurements(row: Dict[str, str]) -> Measurements:
    list_of_time_and_value_pairs: List[Tuple[datetime, float]] = []

    for column_name_in_row, value_in_that_column in row.items():
        if not column_name_in_row.startswith("creatinine_date_"):
            continue

        column_index_text = column_name_in_row.split("_")[-1]
        creatinine_date_text_value = value_in_that_column
        creatinine_result_text_value = row.get(f"creatinine_result_{column_index_text}", "")

        parsed_datetime_value = _safe_dt(creatinine_date_text_value)
        parsed_float_value = _safe_float(creatinine_result_text_value)

        if parsed_datetime_value is None or parsed_float_value is None:
            continue

        list_of_time_and_value_pairs.append((parsed_datetime_value, parsed_float_value))

    list_of_time_and_value_pairs.sort(key=lambda time_and_value: time_and_value[0])

    list_of_datetimes_only = [time_value for time_value, _ in list_of_time_and_value_pairs]
    list_of_creatinine_values_only = [float_value for _, float_value in list_of_time_and_value_pairs]

    return Measurements(times=list_of_datetimes_only, values=list_of_creatinine_values_only)


def nhs_aki_stage(meas: Measurements, age: Optional[float]) -> int:
    """
    Implements the core NHS England AKI warning stage logic using creatinine only.
    """
    if meas.n < 2 or meas.last_time is None or meas.last_value is None:
        return 0

    current_time_point = meas.last_time
    current_creatinine_value = meas.last_value

    previous_measurements_only = [
        (time_item, value_item)
        for (time_item, value_item) in zip(meas.times, meas.values)
        if time_item < current_time_point
    ]
    if not previous_measurements_only:
        return 0

    last_7_days_values = [
        (time_item, value_item)
        for (time_item, value_item) in previous_measurements_only
        if current_time_point - time_item <= timedelta(days=7)
    ]
    lowest_value_last_7_days = min((value_item for _, value_item in last_7_days_values), default=None)

    values_from_8_to_365_days = [
        (time_item, value_item)
        for (time_item, value_item) in previous_measurements_only
        if timedelta(days=8) <= (current_time_point - time_item) <= timedelta(days=365)
    ]
    median_value_8_to_365_days = None
    if values_from_8_to_365_days:
        median_value_8_to_365_days = float(median([value_item for _, value_item in values_from_8_to_365_days]))

    list_of_possible_ratios = []
    if lowest_value_last_7_days and lowest_value_last_7_days > 0:
        list_of_possible_ratios.append(current_creatinine_value / lowest_value_last_7_days)
    if median_value_8_to_365_days and median_value_8_to_365_days > 0:
        list_of_possible_ratios.append(current_creatinine_value / median_value_8_to_365_days)

    highest_ratio_found = max(list_of_possible_ratios) if list_of_possible_ratios else 0.0

    aki_stage_number = 0
    if highest_ratio_found >= 3.0:
        aki_stage_number = 3
    elif highest_ratio_found >= 2.0:
        aki_stage_number = 2
    elif highest_ratio_found >= 1.5:
        aki_stage_number = 1
    else:
        previous_48h_values = [
            (time_item, value_item)
            for (time_item, value_item) in previous_measurements_only
            if current_time_point - time_item <= timedelta(hours=48)
        ]

        if previous_48h_values:
            lowest_value_48h = min(value_item for _, value_item in previous_48h_values)
            if (current_creatinine_value - lowest_value_48h) >= 26.0:
                aki_stage_number = 1

    if aki_stage_number < 3 and current_creatinine_value > 354.0 and highest_ratio_found >= 1.5:
        aki_stage_number = 3

    return aki_stage_number


def sex_to_num(sex: str) -> float:
    cleaned_sex_text = (sex or "").strip().lower()

    if cleaned_sex_text == "m":
        return 1.0
    if cleaned_sex_text == "f":
        return 0.0

    return -1.0


def extract_features(row: Dict[str, str]) -> np.ndarray:
    patient_age_value = _safe_float(row.get("age", "")) or 0.0
    patient_sex_numeric = sex_to_num(row.get("sex", ""))

    measurements_object = parse_measurements(row)

    if measurements_object.n == 0 or measurements_object.last_value is None or measurements_object.last_time is None:
        return np.array([
            patient_age_value, patient_sex_numeric, 0.0,
            0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            0.0, 0.0,
            0.0, 0.0
        ], dtype=float)

    all_values_as_numpy = np.array(measurements_object.values, dtype=float)
    current_time_point = measurements_object.last_time
    current_value = float(measurements_object.last_value)

    minimum_value = float(np.min(all_values_as_numpy))
    maximum_value = float(np.max(all_values_as_numpy))
    median_value = float(np.median(all_values_as_numpy))

    total_time_span_in_days = (
        (measurements_object.last_time - measurements_object.times[0]).total_seconds() / 86400.0
        if measurements_object.n >= 2 else 0.0
    )
    time_since_previous_in_hours = (
        (measurements_object.last_time - measurements_object.times[-2]).total_seconds() / 3600.0
        if measurements_object.n >= 2 else 0.0
    )

    previous_pairs = [
        (time_item, value_item)
        for (time_item, value_item) in zip(measurements_object.times, measurements_object.values)
        if time_item < current_time_point
    ]

    values_in_last_48h = [
        value_item for (time_item, value_item) in previous_pairs
        if (current_time_point - time_item) <= timedelta(hours=48)
    ]
    values_in_last_7d = [
        value_item for (time_item, value_item) in previous_pairs
        if (current_time_point - time_item) <= timedelta(days=7)
    ]
    values_in_8_to_365d = [
        value_item for (time_item, value_item) in previous_pairs
        if timedelta(days=8) <= (current_time_point - time_item) <= timedelta(days=365)
    ]

    lowest_48h_value = float(min(values_in_last_48h)) if values_in_last_48h else float("nan")
    lowest_7d_value = float(min(values_in_last_7d)) if values_in_last_7d else float("nan")
    median_8_to_365_value = float(median(values_in_8_to_365d)) if values_in_8_to_365d else float("nan")

    delta_last_48h = current_value - lowest_48h_value if not math.isnan(lowest_48h_value) else 0.0
    delta_last_7d = current_value - lowest_7d_value if not math.isnan(lowest_7d_value) else 0.0

    ratio_against_7d = (
        (current_value / lowest_7d_value)
        if (not math.isnan(lowest_7d_value) and lowest_7d_value > 0)
        else 0.0
    )
    ratio_against_365d = (
        (current_value / median_8_to_365_value)
        if (not math.isnan(median_8_to_365_value) and median_8_to_365_value > 0)
        else 0.0
    )
    highest_ratio_value = max(ratio_against_7d, ratio_against_365d)

    stage_value_as_float = float(nhs_aki_stage(measurements_object, patient_age_value))

    logged_current_value = math.log1p(max(current_value, 0.0))
    logged_ratio_value = math.log1p(max(highest_ratio_value, 0.0))

    return np.array([
        patient_age_value,
        patient_sex_numeric,
        float(measurements_object.n),

        current_value,
        minimum_value,
        maximum_value,
        median_value,

        delta_last_48h,
        delta_last_7d,
        highest_ratio_value,

        total_time_span_in_days,
        time_since_previous_in_hours,
        stage_value_as_float,

        logged_current_value,
        logged_ratio_value,

        float(current_value > 354.0),
        float(delta_last_48h >= 26.0),
    ], dtype=float)


def read_csv_rows(path: str) -> Tuple[List[Dict[str, str]], List[str]]:
    try:
        with open(path, "r", newline="") as opened_file_handle:
            csv_dictionary_reader = csv.DictReader(opened_file_handle)
            all_rows_as_list = list(csv_dictionary_reader)

            header_names = (csv_dictionary_reader.fieldnames or [])
            return all_rows_as_list, header_names

    except FileNotFoundError as file_error:
        raise SystemExit(f"Input file not found: {path}") from file_error


def write_predictions(path: str, preds: Sequence[str]) -> None:
    with open(path, "w", newline="") as opened_output_file:
        csv_writer_object = csv.writer(opened_output_file)
        csv_writer_object.writerow(("aki",))

        for prediction_value in preds:
            if prediction_value not in ("y", "n"):
                raise SystemExit(f"Invalid prediction value {prediction_value!r}; must be 'y' or 'n'")

            csv_writer_object.writerow((prediction_value,))


def choose_threshold_f3(y_true: np.ndarray, proba: np.ndarray, nhs_flag: np.ndarray) -> float:
    best_threshold_guess = 0.5
    best_f3_score_seen = -1.0

    for threshold_try_value in np.linspace(0.01, 0.99, 99):
        predicted_labels_for_this_threshold = ((proba >= threshold_try_value) | (nhs_flag == 1)).astype(int)

        f3_score_for_this_threshold = fbeta_score(
            y_true, predicted_labels_for_this_threshold, beta=3, zero_division=0
        )

        if f3_score_for_this_threshold > best_f3_score_seen:
            best_f3_score_seen = f3_score_for_this_threshold
            best_threshold_guess = float(threshold_try_value)

    # keep this quiet by default (won't show at INFO level)
    logging.debug("Chosen threshold %.3f (val F3=%.4f)", best_threshold_guess, best_f3_score_seen)

    return best_threshold_guess


def extract_features_and_nhs_flag(row: Dict[str, str]) -> Tuple[np.ndarray, int]:
    patient_age_value = _safe_float(row.get("age", "")) or 0.0

    measurements_object = parse_measurements(row)
    stage_number = nhs_aki_stage(measurements_object, patient_age_value)

    extracted_feature_vector = extract_features(row)
    return extracted_feature_vector, (1 if stage_number >= 1 else 0)


def train(train_path: str, seed: int, validate: bool) -> Tuple[ExtraTreesClassifier, float]:
    all_patient_rows, _unused_header_names = read_csv_rows(train_path)

    list_of_feature_vectors_for_training: List[np.ndarray] = []
    list_of_true_label_values_as_ints: List[int] = []
    list_of_nhs_like_flags_as_ints: List[int] = []

    for single_patient_row_dictionary in all_patient_rows:
        aki_string_value_from_csv = (single_patient_row_dictionary.get("aki", "") or "").strip().lower()
        if aki_string_value_from_csv not in ("y", "n"):
            continue

        feature_vector_for_this_patient = extract_features(single_patient_row_dictionary)
        list_of_feature_vectors_for_training.append(feature_vector_for_this_patient)

        label_value_as_number = 1 if aki_string_value_from_csv == "y" else 0
        list_of_true_label_values_as_ints.append(label_value_as_number)

        patient_age_number = _safe_float(single_patient_row_dictionary.get("age", "")) or 0.0
        measurements_object_for_patient = parse_measurements(single_patient_row_dictionary)
        nhs_flag_value_as_number = (
            1 if nhs_aki_stage(measurements_object_for_patient, patient_age_number) >= 1 else 0
        )
        list_of_nhs_like_flags_as_ints.append(nhs_flag_value_as_number)

    if not list_of_feature_vectors_for_training:
        raise SystemExit("No usable training rows found (missing/invalid aki labels).")

    logging.info("Loaded %d training samples", len(list_of_feature_vectors_for_training))

    training_feature_matrix = np.vstack(list_of_feature_vectors_for_training)
    training_label_array = np.array(list_of_true_label_values_as_ints, dtype=int)
    nhs_flag_array = np.array(list_of_nhs_like_flags_as_ints, dtype=int)

    fraction_of_data_for_validation = 0.2
    X_tr, X_va, y_tr, y_va, nhs_tr, nhs_va = train_test_split(
        training_feature_matrix,
        training_label_array,
        nhs_flag_array,
        test_size=fraction_of_data_for_validation,
        random_state=seed,
        stratify=training_label_array,
    )

    number_of_trees_to_use = 300
    number_of_parallel_jobs = -1
    minimum_leaf_size = 2
    weights_for_each_class = {0: 1.0, 1: 3.0}

    classifier_model_for_aki = ExtraTreesClassifier(
        n_estimators=number_of_trees_to_use,
        random_state=seed,
        n_jobs=number_of_parallel_jobs,
        min_samples_leaf=minimum_leaf_size,
        class_weight=weights_for_each_class,
    )

    logging.info("Training model...")
    classifier_model_for_aki.fit(X_tr, y_tr)

    all_validation_probabilities = classifier_model_for_aki.predict_proba(X_va)
    validation_probabilities_for_positive_class = all_validation_probabilities[:, 1]

    chosen_probability_threshold_value = choose_threshold_f3(
        y_va, validation_probabilities_for_positive_class, nhs_va
    )

    if validate:
        predicted_validation_labels = (
            (validation_probabilities_for_positive_class >= chosen_probability_threshold_value) | (nhs_va == 1)
        ).astype(int)
        f3_score_value = fbeta_score(y_va, predicted_validation_labels, beta=3, zero_division=0)
        logging.info("Validation F3 (beta=3): %.4f", f3_score_value)

    classifier_model_for_aki.fit(training_feature_matrix, training_label_array)

    logging.info("Training complete")
    return classifier_model_for_aki, chosen_probability_threshold_value


def predict(clf: ExtraTreesClassifier, threshold: float, rows: List[Dict[str, str]]) -> List[str]:
    list_of_feature_vectors_from_input: List[np.ndarray] = []
    list_of_nhs_flags_for_input_rows: List[int] = []

    for one_row_from_input_csv in rows:
        feature_vector_output, nhs_flag_output = extract_features_and_nhs_flag(one_row_from_input_csv)
        list_of_feature_vectors_from_input.append(feature_vector_output)
        list_of_nhs_flags_for_input_rows.append(nhs_flag_output)

    feature_matrix_for_prediction = np.vstack(list_of_feature_vectors_from_input)
    nhs_flags_numpy_array = np.array(list_of_nhs_flags_for_input_rows, dtype=int)

    predicted_probability_scores = clf.predict_proba(feature_matrix_for_prediction)[:, 1]
    predicted_boolean_values = (predicted_probability_scores >= threshold) | (nhs_flags_numpy_array == 1)

    output_predictions_as_y_or_n_strings: List[str] = []
    for predicted_boolean_item in predicted_boolean_values:
        output_predictions_as_y_or_n_strings.append("y" if predicted_boolean_item else "n")

    return output_predictions_as_y_or_n_strings


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", default="test.csv", help="Path to test-like CSV (no aki column required).")
    parser.add_argument("--output", default="aki.csv", help="Where to write aki.csv predictions.")
    parser.add_argument("--train", default="/data/training.csv", help="Path to training.csv (default per spec).")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--validate", action="store_true", help="Print a quick held-out F3 during training.")
    flags = parser.parse_args()

    test_rows, _ = read_csv_rows(flags.input)

    clf, threshold = train(flags.train, seed=flags.seed, validate=flags.validate)

    preds = predict(clf, threshold, test_rows)
    write_predictions(flags.output, preds)

    logging.info("Predictions written to %s", flags.output)
    logging.info("Total predictions: %d", len(preds))
    logging.info("Positive predictions: %d", sum(1 for p in preds if p == "y"))


if __name__ == "__main__":
    main()
