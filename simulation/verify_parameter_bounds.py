"""Independently replay local switching bounds on a brand-independent MuJoCo slider."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from verify_mujoco import ROOT, write_csv


def transition(c, age, substeps=32):
    """Measure one sampled map in the scaled coordinates used by the certificate."""
    m, md, k, ke, dt = (c[key] for key in ("m", "md", "k", "ke", "dt"))
    adm = c["mode"] == "admittance"
    model = mj.MjModel.from_xml_string(f"""
    <mujoco><option gravity="0 0 0" integrator="RK4" timestep="{dt/substeps}"/>
      <worldbody><body><joint type="slide" axis="1 0 0"/>
      <geom type="sphere" size=".01" mass="{m}" contype="0" conaffinity="0"/>
      </body></worldbody></mujoco>""")
    data = mj.MjData(model)
    tau = np.sqrt(md/k)
    scale = np.array(([1, tau]*2 if adm else [1, tau]) + [1/ke])
    response = np.zeros((len(scale),len(scale)))
    damping = c["gains"][age]
    wn = 2*np.pi*c["hz"]
    for j, basis in enumerate(np.eye(len(scale))):
        # Small perturbations around maintained contact. Positive x compresses it.
        state = 1e-5*basis/scale
        mj.mj_resetData(model,data)
        x, v = state[:2]
        data.qpos[0],data.qvel[0] = x,v
        fresh = -ke*x
        sensed = state[-1] if age else fresh
        if adm:
            zv = (md*state[3]+dt*(sensed-k*state[2]))/(md+dt*damping+dt*dt*k)
            command = state[2]+dt*zv
        else:
            command = m/md*(-k*x-damping*v)+(m/md-1)*sensed

        def drive(_, d):
            effort = m*(wn**2*(command-d.qpos[0])-2*wn*d.qvel[0]) if adm else command
            d.qfrc_applied[0] = effort-ke*d.qpos[0]

        mj.set_mjcb_control(drive)
        try:
            mj.mj_step(model,data,nstep=substeps)
        finally:
            mj.set_mjcb_control(None)
        end = [data.qpos[0], data.qvel[0]]
        if adm:
            end.extend([command,zv])
        response[:,j] = np.array(end+[fresh])*scale/1e-5
    return response


def verify(refs, out):
    with (refs/"parameter_witnesses.json").open() as f:
        cases = json.load(f)
    rows = []
    for c in cases:
        a, b = (transition(c,i) for i in (0,1))
        r = np.linalg.cholesky(np.asarray(c["metric"])).T
        products = np.eye(len(a))[None, :, :]
        for _ in c["word"]:
            products = np.concatenate((a@products,b@products))
        horizon = len(c["word"])
        upper = np.max(np.linalg.svd(r@products@np.linalg.inv(r),compute_uv=False))**(1/horizon)
        lower = np.max(np.abs(np.linalg.eigvals(products)))**(1/horizon)
        witness = np.eye(len(a))
        for age in c["word"]:
            witness = (a if age == "0" else b) @ witness
        if c["policy"] == "mixed_age_example":
            if max(np.max(np.abs(np.linalg.eigvals(x))) for x in (a, b)) >= 1 or lower <= 1:
                raise AssertionError("Expected stable constant ages and an unstable mixed period")
        replay = np.max(np.abs(np.linalg.eigvals(witness)))**(1/horizon)
        error = max(abs(lo-hi) for lo,hi in [(upper,c["upper"]),(lower,c["lower"]),(replay,lower)])
        if not error < 2e-6:
            raise AssertionError((c["mode"],c["policy"],error))
        rows.append((c["mode"],c["policy"],c["m"],c["ke"],c["hz"],lower,upper,replay))
    if not rows:
        raise ValueError("No parameter certificates provided")
    out.mkdir(parents=True,exist_ok=True)
    write_csv(out/"parameter_bounds.csv",["mode","policy","plant_kg","environment_N_m","servo_Hz",
              "mujoco_lower","mujoco_upper","witness_rho"],rows)
    print(f"Verified {len(rows)} weighted-norm bounds and periodic witnesses using MuJoCo.")


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-dir",type=Path,default=ROOT/"matlab/results")
    parser.add_argument("--output",type=Path,default=ROOT/"simulation/results")
    args=parser.parse_args()
    verify(args.reference_dir,args.output)
