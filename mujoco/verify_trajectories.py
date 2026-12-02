import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from trajectory import JOINTS, Playback, TRAJECTORIES, TRAJECTORY_NAMES


def verify(model, name, tolerance_mm):
    data = mujoco.MjData(model)
    playback = Playback(model, data, name)
    marker = model.geom("marker_contact")
    permitted_pair = tuple(sorted((marker.id, model.geom("table").id)))
    lower_q, upper_q = model.jnt_range[playback.joint_ids].T
    lower_ctrl, upper_ctrl = model.actuator_ctrlrange[playback.motor_ids].T
    paper = model.geom("paper")
    lower_xy = paper.pos[:2] - paper.size[:2]
    upper_xy = paper.pos[:2] + paper.size[:2]
    positions = np.empty_like(playback.points)
    marker_contact = np.zeros(len(playback.times), dtype=bool)
    contact_pairs = {}
    min_q = data.qpos[playback.qpos_ids].copy()
    max_q = min_q.copy()
    peak_speed = np.zeros(len(JOINTS))

    def sample(index):
        mujoco.mj_forward(model, data)
        positions[index] = data.geom_xpos[marker.id]
        positions[index, 2] -= marker.size[0]
        marker_contact[index] = any(
            c.efc_address >= 0 and tuple(sorted(c.geom)) == permitted_pair
            for c in data.contact
        )

    sample(0)
    while playback.index < len(playback.times) - 1:
        index = playback.step()
        q = data.qpos[playback.qpos_ids]
        min_q = np.minimum(min_q, q)
        max_q = np.maximum(max_q, q)
        peak_speed = np.maximum(peak_speed, np.abs(data.qvel[playback.dof_ids]))

        # Contacts from this step describe the state before integration.
        pairs_this_step = set()
        for contact in data.contact:
            if contact.efc_address < 0:
                continue
            pair = tuple(sorted(contact.geom))
            entry = contact_pairs.setdefault(pair, {
                "geoms": [model.geom(int(geom)).name for geom in pair],
                "permitted": pair == permitted_pair,
                "first_time_s": round(data.time - model.opt.timestep, 6),
                "steps": 0,
            })
            if pair not in pairs_this_step:
                entry["steps"] += 1
                pairs_this_step.add(pair)
        if index is not None:
            sample(index)

    error_mm = np.linalg.norm(positions - playback.points, axis=1) * 1000
    down = playback.points[:, 2] == 0
    outside_mm = np.maximum(0, np.maximum(
        lower_xy - positions[:, :2], positions[:, :2] - upper_xy
    ).max(axis=1)) * 1000
    exceeded = (
        (playback.targets < np.maximum(lower_q, lower_ctrl))
        | (playback.targets > np.minimum(upper_q, upper_ctrl))
    ).any(axis=1)
    range_excess = np.rad2deg(np.maximum(0, np.maximum(lower_q - min_q, max_q - upper_q)))
    result = {
        "samples": len(playback.times),
        "duration_s": float(playback.times[-1]),
        "max_error_mm": round(float(error_mm.max()), 6),
        "max_pen_down_error_mm": round(float(error_mm[down].max()), 6),
        "rms_pen_down_error_mm": round(float(np.sqrt(np.mean(error_mm[down] ** 2))), 6),
        "pen_down_samples": int(down.sum()),
        "pen_down_marker_contact_samples": int((down & marker_contact).sum()),
        "pen_down_samples_outside_paper": int((down & (outside_mm > 0)).sum()),
        "max_pen_down_outside_paper_mm": round(float(outside_mm[down].max()), 6),
        "commands_outside_joint_or_actuator_limits": int(exceeded.sum()),
        "simulated_joint_limit_excess_deg": dict(zip(JOINTS, range_excess.round(6).tolist())),
        "peak_simulated_joint_velocity_rad_s": dict(zip(JOINTS, peak_speed.round(6).tolist())),
        "contacts": list(contact_pairs.values()),
    }
    if name == "grid":
        indices = np.flatnonzero(down)
        expected = np.array([
            (x, y) for x in np.linspace(lower_xy[0], upper_xy[0], 5)
            for y in np.linspace(lower_xy[1], upper_xy[1], 7)
        ])
        if not np.array_equal(
            np.unique(playback.points[indices, :2].round(9), axis=0), expected.round(9)
        ) or len(indices) != len(expected):
            raise ValueError("Grid must sample each point of the 5 × 7 A4 grid once")
        points = [
            {
                "target_mm": (playback.points[i] * 1000).round(6).tolist(),
                "measured_mm": (positions[i] * 1000).round(6).tolist(),
                "error_mm": round(float(error_mm[i]), 6),
                "marker_table_contact": bool(marker_contact[i]),
                "on_paper": bool(outside_mm[i] == 0),
                "reached": bool(error_mm[i] <= tolerance_mm and marker_contact[i]),
            }
            for i in indices
        ]
        misses = [point["target_mm"] for point in points if not point["reached"]]
        result["grid"] = {"reached": len(points) - len(misses), "misses_mm": misses, "points": points}
    return result


def main():
    parser = argparse.ArgumentParser(description="Replay and measure the A4 trajectories.")
    parser.add_argument("--output", type=Path, default=TRAJECTORIES / "verification.json")
    parser.add_argument("--tolerance-mm", type=float, default=1.0, help="3D error tolerance for grid targets")
    args = parser.parse_args()
    if not np.isfinite(args.tolerance_mm) or args.tolerance_mm <= 0:
        parser.error("--tolerance-mm must be finite and positive")
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
    results = {
        name: verify(model, name, args.tolerance_mm)
        for name in (*TRAJECTORY_NAMES, "outline-inset")
    }
    report = {
        "mujoco": mujoco.__version__,
        "physics_step_s": model.opt.timestep,
        "grid_tolerance_mm": args.tolerance_mm,
        "trajectories": results,
    }
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    grid = results["grid"]["grid"]
    print(f"Grid: {grid['reached']}/{len(grid['points'])} reached. Report: {args.output}")
    return int(bool(grid["misses_mm"]) or any(
        track["commands_outside_joint_or_actuator_limits"]
        or any(not pair["permitted"] for pair in track["contacts"])
        for track in results.values()
    ))


if __name__ == "__main__":
    raise SystemExit(main())
