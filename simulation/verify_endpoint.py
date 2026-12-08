"""Replay endpoint compliance, step times and common-norm checks using MuJoCo."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco as mj
import numpy as np

from verify_mujoco import ROOT, write_csv

DT = 0.008
MASS = 3.0
STIFFNESS = 200.0
SUBSTEPS = 32


class EndpointSlider:
    def __init__(self, case, hz, damping, environment):
        self.case = case
        self.environment = environment
        omega = 2 * np.pi * hz
        self.kp = MASS * omega**2
        kd = 2 * damping * MASS * omega
        xml = f"""
        <mujoco><option gravity="0 0 0" integrator="RK4" timestep="{DT/SUBSTEPS}"/>
        <worldbody><body><joint type="slide" axis="1 0 0"
          stiffness="{self.kp + environment}" damping="{kd}"/>
        <geom type="sphere" size=".01" mass="{MASS}" contype="0" conaffinity="0"/>
        </body></worldbody></mujoco>"""
        self.model = mj.MjModel.from_xml_string(xml)
        self.data = mj.MjData(self.model)

    def step(self, state, age, applied=0.0, previous_applied=0.0):
        x, sample_motion, z, virtual_motion, old_x = state
        sensed = (previous_applied - self.environment * old_x if age
                  else applied - self.environment * x)
        md, b, lead = (self.case[key] for key in ("Md", "B", "lead"))
        # Solve the implicit virtual spring using the actual endpoint position.
        v_next = (md * virtual_motion / DT + DT * (sensed - STIFFNESS * x)) / (
            md + DT * b + DT**2 * STIFFNESS
        )
        z_next = z + DT * v_next
        reference = z_next + lead * v_next
        self.data.qpos[0] = x
        self.data.qvel[0] = sample_motion / DT
        self.data.qfrc_applied[0] = self.kp * reference + applied
        mj.mj_step(self.model, self.data, nstep=SUBSTEPS)
        return np.array([self.data.qpos[0], DT*self.data.qvel[0], z_next, DT*v_next, x])

    def map(self, age):
        return np.column_stack([self.step(state, age) for state in np.eye(5)])


def step_trial(slider, direct_rollout, deadline):
    states = np.column_stack([slider.step(np.zeros(5), age, 1.0) for age in (0, 1)])
    a = slider.map(1)
    offset = slider.step(np.zeros(5), 1, 1.0, 1.0)
    equilibrium = np.linalg.solve(np.eye(5) - a, offset)[0]
    np.testing.assert_allclose(equilibrium, 1/STIFFNESS, rtol=1e-7)
    first = np.zeros(2, dtype=int)
    peak = 0.0
    trace = [0.0]
    at_deadline = None
    for n in range(1, 1501):  # 12 s from rest under a constant 1 N force
        first[(first == 0) & (states[0] >= 0.9 / STIFFNESS)] = n
        peak = max(peak, float(np.max(states[0])))
        if n == deadline:
            at_deadline = STIFFNESS * min(states[0])
        if n <= 400:
            trace.append(1000*states[0, 1])
        if direct_rollout:
            states = np.column_stack([slider.step(y, 1, 1.0, 1.0) for y in states.T])
        else:
            states = a @ states + offset[:, None]
    if not first.all() or np.max(abs(states[0] - equilibrium)) > 1e-6:
        raise AssertionError("Incomplete free-space step")
    return DT*first, max(0.0, 100*(STIFFNESS*peak-1)), equilibrium, trace, at_deadline


def verify(refs, output):
    certificates = json.loads((refs / "endpoint_certificates.json").read_text())
    with (refs / "endpoint_designs.csv").open() as stream:
        designs = {r["case_id"]: r for r in csv.DictReader(stream)}
    policies = {key: row["policy"] for key, row in designs.items()}
    with (refs / "endpoint_steps.csv").open() as stream:
        steps = list(csv.DictReader(stream))
    validation = []
    traces = {policy: [] for policy in policies.values()}
    for case in certificates:
        metric = np.asarray(case["R"])
        policy, ke = case["policy"], case["ke"]
        for row in steps:
            if policies[row["case_id"]] != policy:
                continue
            hz, damping = (float(row[k]) for k in ("servo_Hz", "damping"))
            slider = EndpointSlider(case, hz, damping, ke)
            norm = max(np.linalg.norm(metric @ slider.map(age) @ np.linalg.inv(metric), 2)
                       for age in (0, 1))
            if norm > case["upper"] + 1e-7 or norm >= 1:
                raise AssertionError((policy, ke, hz, damping, norm))
            fresh = stale = overshoot = compliance = at_deadline = ""
            if ke == 0:
                # Directly integrate all 1,500 periods at the center and four corners.
                direct = ((np.isclose(hz, 12) and np.isclose(damping, 1))
                          or (hz in (10.8, 13.2) and damping in (0.8, 1.2)))
                design = designs[row["case_id"]]
                deadline = round(float(design["certified_t90_s"]) / DT)
                (fresh, stale), overshoot, compliance, trace, at_deadline = step_trial(slider, direct, deadline)
                if at_deadline < float(design["displacement_floor"]) - 1e-7:
                    raise AssertionError("MuJoCo response is below the MATLAB displacement bound")
                traces[policy].append(trace)
                np.testing.assert_allclose([fresh, stale], [float(row["fresh_t90_s"]),
                                           float(row["stale_t90_s"])], atol=1e-8)
                np.testing.assert_allclose(overshoot, float(row["overshoot_pct"]), atol=1e-5)
            validation.append((policy, ke, hz, damping, norm, fresh, stale, overshoot, compliance, at_deadline))
    if len(validation) != 3 * len(steps) or not validation:
        raise AssertionError("Missing stiffness or step cases")
    output.mkdir(parents=True, exist_ok=True)
    write_csv(output / "endpoint_validation.csv",
              ["policy", "environment_N_m", "servo_Hz", "damping", "sampled_norm",
               "fresh_t90_s", "stale_t90_s", "overshoot_pct", "compliance_m_N",
               "deadline_displacement_fraction"], validation)
    with (refs / "endpoint_ablation.csv").open() as stream:
        for row in csv.DictReader(stream):
            case = {key: float(row[key]) for key in ("Md", "B", "lead")}
            slider = EndpointSlider(case, 12, 1, 24000)
            radii = [max(abs(np.linalg.eigvals(slider.map(age)))) for age in (0, 1)]
            np.testing.assert_allclose(radii, [float(row["rho_fresh"]), float(row["rho_stale"])],
                                       atol=1e-7, rtol=0)
    fig, ax = plt.subplots(figsize=(7.5, 4.2), layout="constrained")
    colors = {"baseline": "#54606b", "no_lead": "#365ba0", "with_lead": "#b94b27"}
    labels = {"baseline": "Baseline", "no_lead": "Retuned, no lead", "with_lead": "Retuned with lead"}
    for policy, collection in traces.items():
        y = np.asarray(collection)
        t = DT*np.arange(y.shape[1])
        ax.fill_between(t, y.min(axis=0), y.max(axis=0), color=colors[policy], alpha=.18)
        ax.plot(t, np.median(y, axis=0), color=colors[policy], label=labels[policy])
    ax.axhline(4.5, color="#666666", linestyle=":", linewidth=1, label="90% of 5 mm")
    ax.set(xlabel="Time from 1 N step (s)", ylabel="Actual endpoint displacement (mm)",
           title="One-period-old force feedback at matched static compliance")
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False)
    fig.savefig(output / "endpoint-response.png", dpi=160)
    plt.close(fig)
    print(f"Verified {len(validation)} MuJoCo stability cases and {len(steps)} stepped plants.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-dir", type=Path, default=ROOT/"matlab/results")
    parser.add_argument("--output", type=Path, default=ROOT/"simulation/results")
    args = parser.parse_args()
    verify(args.reference_dir, args.output)
