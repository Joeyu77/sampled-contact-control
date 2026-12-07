"""Reproduce six-joint UR16e contact experiments without a robot or renderer."""
import argparse
import csv
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PERIOD = 0.008
PRELOAD = 5.0  # N, compressive equilibrium force
POSES = {
    "project_start": [-117.88, -102.83, -81.13, -176.84, -92.72, 147.87],
    "bent": [0, -90, 90, -90, -90, 0],
    "raised": [0, -75, 30, -30, 45, 45],
}
PATTERNS = {"alternating": [0, 1] * 4, "clustered": [0] * 4 + [1] * 4,
            "long_burst": [0] * 8 + [1] * 8, "all_stale": [1] * 8}


class ContactTrial:
    def __init__(self, pose, mode, stiffness, damping, substeps, *, stale_damping=None,
                 servo_hz=12, robot="ur16e"):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "matlab/model" / f"{robot}.urdf"))
        self.data = mj.MjData(self.model)
        self.model.opt.gravity[:] = 0  # ideal gravity compensation
        self.model.opt.integrator = mj.mjtIntegrator.mjINT_RK4
        self.model.opt.timestep = PERIOD / substeps
        self.substeps = substeps
        self.pose = np.deg2rad(POSES[pose])
        self.mode, self.stiffness, self.damping = mode, stiffness, damping
        self.stale_damping = damping if stale_damping is None else stale_damping
        # In the pinned URDF the two fixed translations wrist_3 -> tool0 are zero.
        self.tip = self.model.body("wrist_3_link").id
        self.jac = np.zeros((3, 6))
        self.data.qpos[:] = self.pose
        mj.mj_forward(self.model, self.data)
        self.origin = self.data.xpos[self.tip, 2]
        jac = self.normal_jacobian().copy()
        matrix = np.zeros((6, 6))
        mj.mj_fullM(self.model, self.data, matrix)
        inverse_times_j = np.linalg.solve(matrix, jac)
        self.mass = 1.0 / (jac @ inverse_times_j)
        self.lift = self.mass * inverse_times_j
        self.wn = 2.0 * np.pi * servo_hz
        self.command = 0.0

    def normal_jacobian(self):
        mj.mj_jacBody(self.model, self.data, self.jac, None, self.tip)
        return self.jac[2]

    def displacement(self):
        return self.data.xpos[self.tip, 2] - self.origin

    def force(self, x):
        # Increment about a unilateral preloaded spring; no tensile force.
        return PRELOAD - max(0.0, PRELOAD + self.stiffness * x)

    def apply_forces(self, model, data):
        jac = self.normal_jacobian()
        x = self.displacement()
        effort = self.command
        if self.mode == "admittance":
            effort = self.mass * (self.wn**2 * (self.command - x)
                                  - 2 * self.wn * (jac @ data.qvel))
        # The constant actuator preload cancels the static contact load.
        data.qfrc_applied[:] = jac * (effort + self.force(x))

    def run(self, initial, pattern, cycles=1, record=False):
        data, model = self.data, self.model
        mj.mj_resetData(model, data)
        data.qpos[:] = self.pose + self.lift * initial[0]
        data.qvel[:] = self.lift * initial[1]
        offset, velocity = initial[2:4] if self.mode == "admittance" else (0., 0.)
        previous_force = initial[-1]
        self.command = 0.0
        history = []
        mj.set_mjcb_control(self.apply_forces)
        try:
            for sample in range(cycles * len(pattern)):
                mj.mj_forward(model, data)
                x = self.displacement()
                v = self.normal_jacobian() @ data.qvel
                fresh = self.force(x)
                age = pattern[sample % len(pattern)]
                if age not in (0, 1):
                    raise ValueError("Force sample age must be zero or one period")
                damping = self.stale_damping if age else self.damping
                sensed = previous_force if age else fresh
                previous_force = fresh
                if self.mode == "impedance":
                    ratio = self.mass / 2
                    self.command = ratio * (-200*x - damping*v) + (ratio-1)*sensed
                else:
                    velocity = ((2*velocity + PERIOD*(sensed - 200*offset)) /
                                (2 + PERIOD*damping + PERIOD**2*200))
                    offset += PERIOD * velocity
                    self.command = offset
                if record:
                    history.append((sample*PERIOD, x, fresh, age, PRELOAD-fresh))
                mj.mj_step(model, data, nstep=self.substeps)
            mj.mj_forward(model, data)
            end = [self.displacement(), self.normal_jacobian() @ data.qvel]
            if self.mode == "admittance":
                end.extend([offset, velocity])
            end.append(previous_force)
            return np.array(end), history
        finally:
            mj.set_mjcb_control(None)

    def eigen_radius(self, pattern):
        # Linearize the engine's measured normal I/O map about loaded rest.
        # Joint perturbations initially use the minimum kinetic-energy lift.
        scales = [1e-6, 1e-4]
        if self.mode == "admittance":
            scales += [1e-6, 1e-4]
        scales += [1e-3]
        columns = []
        for direction, epsilon in zip(np.eye(len(scales)), scales):
            plus, _ = self.run(epsilon*direction, pattern)
            minus, _ = self.run(-epsilon*direction, pattern)
            columns.append((plus-minus)/(2*epsilon))
        return max(abs(np.linalg.eigvals(np.column_stack(columns))))**(1/len(pattern))


def write_csv(path, header, rows):
    with path.open("w", newline="", encoding="utf8") as out:
        writer = csv.writer(out)
        writer.writerow(header)
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"simulation/results")
    parser.add_argument("--reference-dir", type=Path, default=ROOT/"matlab/results")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    results, traces = [], []
    for pose, mode, ke in [("project_start", "impedance", 40000),
                           ("raised", "admittance", 21750)]:
        for b in [40, 44]:
            for steps in [8, 16]:
                trial = ContactTrial(pose, mode, ke, b, steps)
                for label, pattern in PATTERNS.items():
                    rho = trial.eigen_radius(pattern)
                    results.append((pose, mode, ke, b, PERIOD/steps, label, trial.mass, rho))
                    if steps == 16 and label != "all_stale":
                        size = 5 if mode == "admittance" else 3
                        s = np.zeros(size); s[1] = 0.0005
                        _, history = trial.run(s, pattern, 192//len(pattern), record=True)
                        traces.extend((pose, mode, ke, b, label, *row) for row in history)
    # Cross-check independently implemented MATLAB predictions. Both physics
    # timesteps must agree even in the admittance case near the unit circle.
    with (args.reference_dir/"delay_order.csv").open() as src:
        grid = {(r["pose"],r["mode"],int(r["contact_N_m"])): r for r in csv.DictReader(src)}
    with (args.reference_dir/"damping_design.csv").open() as src:
        designs = {(r["pose"],r["mode"],int(r["damping_Ns_m"])): r for r in csv.DictReader(src)}
    with (args.reference_dir/"stability.csv").open() as src:
        masses = {r["pose"]: float(r["mass_kg"]) for r in csv.DictReader(src)}
    for pose, mode, ke, b, _, label, mass, rho in results:
        if abs(mass - masses[pose]) > 1e-7:
            raise AssertionError(("apparent mass", pose, mass, masses[pose]))
        if label != "all_stale" and rho > float(designs[pose,mode,b]["worst_rho_16"]) + 5e-5:
            raise AssertionError(("16-sample periodic bound", pose, mode, b, label, rho))
        if b == 40 and label in {"alternating", "clustered"}:
            expected = float(grid[pose,mode,ke]["rho_"+label])
        elif label == "all_stale":
            expected = float(designs[pose,mode,b]["all_stale_rho"])
        else:
            continue
        if abs(rho - expected) > 5e-5 or (rho < 1) != (expected < 1):
            raise AssertionError((pose, mode, label, rho, expected))
    if min(row[-1] for row in traces) <= 0:
        raise AssertionError("Trajectory left the preloaded contact regime")
    write_csv(args.output/"validation.csv", ["pose","mode","contact_N_m","damping_Ns_m",
              "physics_step_s","pattern","mass_kg","rho_per_sample"], results)
    write_csv(args.output/"trajectories.csv", ["pose","mode","contact_N_m","damping_Ns_m",
              "pattern","t_s","delta_x_m","delta_force_N","age_samples","compression_N"], traces)
    print(f"MuJoCo {mj.__version__}: {len(results)} period maps; {len(traces)} trajectory samples")


if __name__ == "__main__":
    main()
