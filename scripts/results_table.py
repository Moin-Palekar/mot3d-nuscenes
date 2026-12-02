"""Turns nuScenes tracking scorer output into markdown tables for the README.

Usage:
  python3 scripts/results_table.py summary <label>=<eval_dir> [<label>=<eval_dir> ...]
  python3 scripts/results_table.py per-class <eval_dir>

Each eval_dir is a folder written by scripts/evaluate.sh (it holds metrics_summary.json).
"""

import json
import sys


def load(eval_dir):
    with open(f"{eval_dir}/metrics_summary.json") as f:
        return json.load(f)


def summary(pairs):
    print("| Run | AMOTA | AMOTP (m) | Recall | ID switches |")
    print("|---|---|---|---|---|")
    for pair in pairs:
        label, eval_dir = pair.split("=", 1)
        m = load(eval_dir)
        print(f"| {label} | {m['amota']:.3f} | {m['amotp']:.3f} | {m['recall']:.3f} | {int(m['ids'])} |")


def per_class(eval_dir):
    m = load(eval_dir)
    lm = m["label_metrics"]
    print("| Class | AMOTA | AMOTP (m) | Recall | ID switches |")
    print("|---|---|---|---|---|")
    for name in sorted(lm["amota"]):
        print(f"| {name} | {lm['amota'][name]:.3f} | {lm['amotp'][name]:.3f} | "
              f"{lm['recall'][name]:.3f} | {int(lm['ids'][name])} |")
    print(f"| **overall** | **{m['amota']:.3f}** | {m['amotp']:.3f} | {m['recall']:.3f} | {int(m['ids'])} |")


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "summary":
        summary(sys.argv[2:])
    elif len(sys.argv) == 3 and sys.argv[1] == "per-class":
        per_class(sys.argv[2])
    else:
        print(__doc__)
        sys.exit(2)
