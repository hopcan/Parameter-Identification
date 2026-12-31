"""Reproduce the five-segment RS collection route from the original train NPZ."""

import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np


def rebuild(source, output):
    # The stationary knot indices below apply only to this 50 Hz recording plan.
    if sha256(source.read_bytes()).hexdigest() != (
        "5c3f69101a97af3170481dd2351c805c5bf6586307dc1be996b5d37c6aa4cbb3"
    ):
        raise ValueError("Expected the original 3482-sample rs_train_traj.npz from 47dd8ab")
    with np.load(source, allow_pickle=False) as data:
        plan = dict(data)

    end2, start3, end3, start5 = 1125, 1250, 1650, 2300
    steps = start3 - end2
    duration = steps * plan["dt"]
    # Retrace 2 -> 3 in reverse. A direct 3 -> 5 blend exceeds the reach limit.
    # Match the SDK's eight-decimal command knots on the new 2 -> 5 quintic.
    q2, q5 = np.round(plan["q_des"][[end2, start5]], 8)
    u = np.arange(1, steps)[:, None] / steps
    delta = q5 - q2
    forward = {
        "q_des": q2 + delta * u**3 * (10 + u * (-15 + 6 * u)),
        "qd_des": delta * 30 * u**2 * (1 - u)**2 / duration,
        "qdd_des": delta * 60 * u * (1 - u) * (1 - 2 * u) / duration**2,
    }
    for key, bridge in forward.items():
        original = plan[key]
        back = original[end2:start3][::-1]
        if key == "qd_des":
            back = -back
        plan[key] = np.vstack((original[:end3 + 1], back, bridge, original[start5:]))

    plan["qpos"] = plan["q_des"]
    plan["time"] = plan["time"][:len(plan["q_des"])]
    plan["duration"] = plan["time"][-1]
    plan["centers"] = np.delete(plan["centers"], 3, axis=0)
    plan["n_segments"] = len(plan["centers"])
    segments = np.delete(plan["fourier_segments"], 3, axis=0)
    segments[3:] -= (start5 - end3 - 2 * steps) * plan["dt"]
    plan["fourier_segments"] = segments

    output.mkdir(exist_ok=True, parents=True)
    np.savez(output / "rs_train_traj.npz", **plan)
    np.savetxt(output / "rs_train_traj.csv", np.column_stack((plan["time"], plan["q_des"])),
               fmt=["%.6f"] + ["%.8f"] * 6, delimiter=",", comments="",
               header="time," + ",".join(plan["names"]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="original rs_train_traj.npz")
    parser.add_argument("output", type=Path, help="output directory")
    args = parser.parse_args()
    rebuild(args.source, args.output)
