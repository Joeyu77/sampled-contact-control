"""Cross-check scheduled damping, arm transfer and free-space response in MuJoCo."""
import argparse
import csv
from pathlib import Path

import numpy as np
from verify_mujoco import ContactTrial, ROOT, PERIOD, write_csv


def read(path):
    with path.open() as src:
        return list(csv.DictReader(src))


class FreeForceStep(ContactTrial):
    """A small constant external load in free space, starting from rest."""
    load = 0.01

    def force(self, x):
        return self.load


def verify(reference, output):
    cases = read(reference/"age_damping.csv")
    sensitivity = read(reference/"age_sensitivity.csv")
    checks = []
    for case in cases:
        checks.append(("nominal", case))
        if case["policy"].startswith("robust"):
            held = [r for r in sensitivity if r["mode"] == case["mode"]
                    and r["policy"] == case["policy"] and r["in_robust_design_grid"] == "0"]
            checks.append(("held_out", case | max(held, key=lambda r: float(r["worst_rho_12"]))))
    checks.extend(("transfer", r) for r in read(reference/"arm_transfer.csv"))
    maps = []
    for study, case in checks:
        word = case["worst_word_12"]
        if len(word) != 12 or set(word) - {"0", "1"}:
            raise ValueError(f"Invalid twelve-sample word: {word}")
        expected = float(case["worst_rho_12"])
        hz = float(case.get("servo_Hz", 12))
        robot = case.get("robot", "ur16e")
        for steps in (8, 16):
            trial = ContactTrial(case["pose"], case["mode"], float(case["contact_N_m"]),
                                 float(case["fresh_B"]), steps, stale_damping=float(case["stale_B"]),
                                 servo_hz=hz, robot=robot)
            if "mass_kg" in case and abs(trial.mass - float(case["mass_kg"])) > 1e-7:
                raise AssertionError(("URDF mass", robot, trial.mass, case["mass_kg"]))
            actual = trial.eigen_radius([int(bit) for bit in word])
            if abs(actual-expected) > 5e-5 or (actual < 1) != (expected < 1):
                raise AssertionError((study, robot, case["mode"], word, actual, expected))
            maps.append((study, robot, case["mode"], case["policy"], case["contact_N_m"],
                         hz, word, PERIOD/steps, expected, actual))
    write_csv(output/"age_validation.csv", ["study","robot","mode","policy","contact_N_m",
              "servo_Hz","pattern","step_s","matlab_rho","mujoco_rho"], maps)

    response = []
    for case in cases:
        if not case["policy"].startswith("robust"):
            continue
        mode = case["mode"]
        trial = FreeForceStep(case["pose"], mode, 0, float(case["fresh_B"]), 16,
                              stale_damping=float(case["stale_B"]))
        final_x = trial.load / 200
        if mode == "admittance":
            final_x += trial.load / (trial.mass * trial.wn**2)
        for name, pattern in [("fresh",[0]), ("alternating",[0,1]), ("stale",[1])]:
            _, trace = trial.run(np.zeros(5 if mode == "admittance" else 3), pattern,
                                 250//len(pattern), record=True)
            t90 = next(t for t, x, *_ in trace if x >= .9*final_x)
            expected = float(case[name+"_t90_s"])
            if abs(t90-expected) > PERIOD+1e-9:
                raise AssertionError((mode, name, t90, expected))
            response.append((mode, case["policy"], name, expected, t90))
    write_csv(output/"free_response.csv", ["mode","policy","timing","matlab_t90_s","mujoco_t90_s"], response)
    print(f"Verified {len(maps)} period maps and {len(response)} free-space steps.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-dir", type=Path, default=ROOT/"matlab/results")
    parser.add_argument("--output", type=Path, default=ROOT/"simulation/results")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    verify(args.reference_dir, args.output)
