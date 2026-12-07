"""Run the offline experiments and compare regenerated numerical data to the published CSVs."""
import argparse
import csv
from itertools import zip_longest
import math
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def run(*args):
    subprocess.run([str(a) for a in args], cwd=ROOT, check=True)


def compare(reference, actual):
    with reference.open(encoding="utf-8-sig", newline="") as f, actual.open(
            encoding="utf-8-sig", newline="") as g:
        original, generated = csv.DictReader(f), csv.DictReader(g)
        if original.fieldnames != generated.fieldnames:
            raise ValueError(f"{actual.name}: columns changed")
        for rownum, (old, new) in enumerate(zip_longest(original, generated), 2):
            if old is None or new is None:
                raise ValueError(f"{actual.name}: row count changed")
            for key, expected in old.items():
                observed = new[key]
                if observed == expected:
                    continue
                # Tied periodic products may have different maximizers.
                # Compare the attained radius; MuJoCo separately replays the selected words.
                if key in {"worst_word_12","worst_pattern_16"} or (key == "pattern" and actual.name == "age_validation.csv"):
                    if len(observed) == len(expected) and not set(observed) - {"0","1"}:
                        continue
                try:
                    equal = math.isclose(float(expected), float(observed), rel_tol=2e-6, abs_tol=1e-8)
                except (ValueError, TypeError):
                    equal = False
                if not equal:
                    raise ValueError(f"{actual.name}:{rownum} {key}: expected {expected}, got {observed}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=["all","offline","matlab"], default="all",
                        help="offline runs C++ and MuJoCo using the published MATLAB reference")
    parser.add_argument("--output", type=Path, default=ROOT/"build/reproductions")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix="run-", dir=args.output.resolve()))
    print(f"Results: {output}", flush=True)
    refs = ROOT/"matlab/results"
    if args.suite in ("all","matlab"):
        refs = output/"matlab"
        escaped = refs.as_posix().replace("'", "''")
        run("matlab", "-batch", f"addpath('matlab'); run_contact_study('{escaped}'); studyAgeDamping('{escaped}');")
        for source in sorted((ROOT/"matlab/results").glob("*.csv")):
            compare(source, refs/source.name)
    if args.suite in ("all","offline"):
        binary = output/"cpp"
        run("cmake","-S",ROOT,"-B",binary,"-G","Ninja","-DCMAKE_BUILD_TYPE=Release","-DBUILD_TESTING=ON")
        run("cmake","--build",binary)
        run("ctest","--test-dir",binary,"--output-on-failure")
        with (output/"pulse.csv").open("w") as pulse:
            executable = "compliance_response.exe" if sys.platform=="win32" else "compliance_response"
            subprocess.run([binary/executable], stdout=pulse, check=True)
        simulation = output/"simulation"
        for script in ["verify_mujoco.py", "verify_age_damping.py"]:
            run(sys.executable, ROOT/"simulation"/script, "--output",simulation,"--reference-dir",refs)
        for source in sorted((ROOT/"simulation/results").glob("*.csv")):
            compare(source, simulation/source.name)
        run(sys.executable,ROOT/"simulation/plot_delay_results.py","--results",simulation)
        run(sys.executable,ROOT/"simulation/plot_arm_comparison.py","--reference-dir",refs,
            "--output",simulation/"arm-comparison.png")
    print(f"{args.suite}: all numerical comparisons passed", flush=True)


if __name__ == "__main__":
    main()
