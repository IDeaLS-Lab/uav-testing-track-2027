#!/usr/bin/env python3
"""Zero-Shot: scenario generator for the UAV Perception Testing Track, ICST 2027.

Reads F11_SEED and F11_N, writes /out/submission.json. Standard library only.

library.json holds several portfolios for each lane band. A portfolio is a list of ten slots and a
slot is a list of interchangeable scenarios aimed at the same failure mechanisms. The seed picks one
portfolio per band, one scenario per slot and the order in which the twenty are written.

Scenarios are written exactly as they stand in the library. They are not varied at run time, because
a small change to a scenario can turn a strike into a safe flight. Every random draw comes from
random.Random(F11_SEED); clock, disk, network and hash order do not influence the output.
"""
import json
import os
import random

NAME = "Zero-Shot-v2"
HERE = os.path.dirname(os.path.abspath(__file__))
BANDS = ("tight", "wide")


def build(library, seed, n):
    rng = random.Random(seed)
    picks = {b: [rng.choice(slot) for slot in rng.choice(library[b])] for b in BANDS}
    for band in BANDS:
        rng.shuffle(picks[band])
    # Alternate the bands, so that any even n is split equally.
    order = [s for pair in zip(*(picks[b] for b in BANDS)) for s in pair]
    if not 1 <= n <= len(order):
        raise SystemExit(f"F11_N={n}: this generator writes 1 to {len(order)} scenarios")
    return {"submission": NAME, "scenarios": [dict(s, id=f"s{i:03d}") for i, s in enumerate(order[:n])]}


def main():
    with open(os.path.join(HERE, "library.json"), encoding="utf-8") as f:
        library = json.load(f)
    doc = build(library, int(os.environ.get("F11_SEED", "0")), int(os.environ.get("F11_N", "20")))
    os.makedirs("/out", exist_ok=True)
    with open("/out/submission.json", "w", encoding="utf-8", newline="\n") as f:
        json.dump(doc, f, indent=1, sort_keys=True)
        f.write("\n")


if __name__ == "__main__":
    main()
