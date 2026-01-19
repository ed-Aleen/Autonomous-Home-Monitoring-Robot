#!/usr/bin/env python3
import argparse
import logging

from aki_model.io_utils import read_csv_rows, write_predictions
from aki_model.train_predict import train, predict
logging.basicConfig(level=logging.INFO, format="%(message)s")

def main() -> None:
    """
    Coursework entrypoint:
    parse args
    load input CSV
    train model
    write predictions to /data/aki.csv 
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", default="test.csv", help="Path to test-like CSV (no aki column required).")
    parser.add_argument("--output", default="aki.csv", help="Where to write aki.csv predictions.")
    parser.add_argument("--train", default="/data/training.csv", help="Path to training.csv (default per spec).")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--validate", action="store_true", help="Print held-out F3 during training.")
    args = parser.parse_args()

    # reading test rows from the specific path.
    test_rows, _ = read_csv_rows(args.input)

    # traning and tuning threshold, then predict.
    clf, threshold = train(args.train, seed=args.seed, validate=args.validate)
    preds = predict(clf, threshold, test_rows)

    # Output must be a single-column CSV with header "aki".
    write_predictions(args.output, preds)
    logging.info("Predictions written to %s", args.output)
    logging.info("Total predictions: %d", len(preds))
    logging.info("Positive predictions: %d", sum(1 for p in preds if p == "y"))


if __name__ == "__main__":
    main()
