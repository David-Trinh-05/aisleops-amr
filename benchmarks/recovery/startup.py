"""Replay just the startup phase of two warehouse trials. No fault injection."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from pathlib import Path

from run import ROOT, code_identity, run_trial


def trial(task):
    index, jobs, path, scenario, seed, fingerprint, signal_only = task
    result = run_trial(ROOT, path, scenario, seed, "recover", fingerprint, startup_only=True,
                       signal_only=signal_only)
    return dict(result, index=index, jobs=jobs)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--jobs", type=int, choices=(1, 4), required=True)
    parser.add_argument("--rounds", type=int, default=2, help="four starts per round")
    parser.add_argument("--signal-only", action="store_true", help="control experiment using legacy teardown")
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("rounds must be positive")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    fingerprint = sha256(code_identity(ROOT).encode() + Path(__file__).read_bytes()).hexdigest()
    cases = [("nominal", 89), ("deliver", 41)] * 2
    with ProcessPoolExecutor(max_workers=args.jobs) as pool, (output / "starts.jsonl").open("w") as log:
        for batch in range(args.rounds):
            tasks = []
            for offset, (case, seed) in enumerate(cases):
                index = 4 * batch + offset
                tasks.append((index, args.jobs, output / str(index), case, seed, fingerprint, args.signal_only))
            for row in pool.map(trial, tasks):
                print(json.dumps(row, separators=(",", ":")), file=log, flush=True)
                print(row["index"], row["scenario"], row["outcome"], row.get("reason", ""), row["teardown"], flush=True)


if __name__ == "__main__":
    main()
