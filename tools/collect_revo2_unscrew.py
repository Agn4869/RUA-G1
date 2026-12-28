"""Collect successful 20 Hz demonstrations as Parquet + paired RGB JPEGs."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import cv2
import mujoco as mj
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim.revo2 import ARMS, HANDS, TIPS, Revo2, FPS, TURN, LIFT

from sim import revo2_transfer as transfer

CAMERAS = ("head", "third_view")
TASK = "unscrew_cap"
WIDTH, HEIGHT = 320, 240


def save_json(path, obj):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(obj, indent=2), encoding="utf8")
    temp.replace(path)


def verify(folder, scene):
    """Decode all images and replay only saved actions, without invoking IK teacher."""
    meta = json.loads((folder / "episode.json").read_text())
    scene.reset(**meta["params"])
    table = pq.read_table(folder / "frames.parquet")
    if not len(table) or len(table) != meta["frames"]:
        raise ValueError("frame count")
    peak = np.zeros(10)
    for i, row in enumerate(table.to_pylist()):
        if row["frame_index"] != i or row["timestamp"] != i / FPS:
            raise ValueError("frame alignment")
        for camera in CAMERAS:
            path = folder / row["observation.images." + camera]
            rgb = cv2.imdecode(
                np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR
            )
            if rgb is None or rgb.shape != (HEIGHT, WIDTH, 3) or rgb.std() < 1:
                raise ValueError(path)
        state = np.array(row["observation.state"])
        action = np.array(row["action"])
        if (
            state.shape != (36,)
            or action.shape != (26,)
            or not np.isfinite(np.r_[state, action]).all()
        ):
            raise ValueError("invalid state/action")
        if np.any((state[-10:] < 0) | (state[-10:] > 1)):
            raise ValueError("pressure")
        peak = np.maximum(peak, state[-10:])
        if not np.allclose(state, scene.state, rtol=1e-5, atol=1e-5):
            raise ValueError("state or tactile replay drift")
        if row["success"] != scene.success or not np.allclose(
            [row["turn_rad"], row["lift_m"]],
            [scene.d.joint("turn").qpos[0], scene.d.joint("lift").qpos[0]],
            atol=1e-6,
        ):
            raise ValueError("replay drift")
        if isinstance(scene, transfer.Transfer):
            if (
                not np.allclose(
                    row["bottle_pose"], scene.d.joint("bottle_pose").qpos, atol=1e-6
                )
                or row["released"] != scene.released
                or row["clear"] != scene.clear
            ):
                raise ValueError("bottle or thread replay drift")
        scene.d.ctrl[:] = action
        scene.tick("replay")
    if (
        not np.allclose(
            [meta["turn_rad"], meta["lift_m"]],
            [scene.d.joint("turn").qpos[0], scene.d.joint("lift").qpos[0]],
            atol=1e-6,
        )
        or not scene.success
        or not row["success"]
        or min(peak[:5].max(), peak[5:].max()) <= 0
    ):
        raise ValueError("missing bilateral contact or failed replay")
    print(
        f"episode_{row['episode_index']:06}",
        len(table),
        "frames, replay",
        np.round([scene.d.joint("turn").qpos[0], scene.d.joint("lift").qpos[0]], 4),
        "touch",
        peak.round(3),
        flush=True,
    )


def make_scene(profile, bottle, calibration=None):
    if profile in ("transfer", "paced"):
        if bottle != "photo":
            raise ValueError("Transfer grip is tuned for the lime bottle only")
        if profile == "paced":
            from sim.revo2_paced import Paced

            return Paced(profile=calibration)
        return transfer.Transfer(profile=calibration)
    if profile == "fixture":
        if calibration is not None:
            raise ValueError("calibration requires transfer")
        return Revo2(bottle)
    raise ValueError(profile)


def collect(
    out,
    episodes,
    seed,
    bottle="photo",
    profile="transfer",
    calibration=None,
    resume=False,
):
    scene = make_scene(profile, bottle, calibration)
    realistic = profile in ("transfer", "paced")
    rng = np.random.default_rng(seed)
    out.mkdir(parents=True, exist_ok=True)
    if not resume and any(out.iterdir()):
        raise FileExistsError(f"Choose an empty output directory: {out}")
    info = dict(
        object_model=(
            "maidong_lime_600ml_v2" if bottle == "photo" else "maidong_openarm_600ml_v2"
        ),
        bottle=bottle,
        profile=profile,
        thread_pitch_m=scene.profile.pitch_m if realistic else None,
        calibration=asdict(scene.profile) if realistic else None,
        pressure_full_scale_n=15,
        action_dtype="float64",
        task=TASK,
        fps=FPS,
        seed=seed,
        requested=episodes,
        episodes=0,
        state=ARMS + HANDS + ["touch." + t for t in TIPS],
        action=ARMS + HANDS,
        cameras=list(CAMERAS),
        rgb_shape=[HEIGHT, WIDTH, 3],
        turn_rad=scene.turn_threshold if realistic else TURN,
        lift_m=transfer.LIFT if realistic else LIFT,
        action_alignment="position targets (rad) applied over [t,t+1/fps)",
        image_paths="relative to the episode folder",
        mujoco=mj.__version__,
    )
    first = 0
    if resume:
        saved = json.loads((out / "info.json").read_text())
        if any(saved.get(k) != v for k, v in info.items() if k != "episodes"):
            raise ValueError("Resume requires the original settings")
        info = saved
        # Recover an episode committed between the directory rename and info update.
        while (folder := out / f"episode_{info['episodes']:06}").is_dir():
            verify(folder, scene)
            info["attempts"] = (
                json.loads((folder / "episode.json").read_text())["attempt"] + 1
            )
            info["episodes"] += 1
        first = info.get("attempts", 0)
        rng.random((first, 4))
    save_json(out / "info.json", info)
    if info["episodes"] >= episodes:
        return
    with mj.Renderer(scene.m, HEIGHT, WIDTH) as renderer:
        for attempt in range(first, episodes * 4):
            print(
                f"attempt {attempt}, verified {info['episodes']}/{episodes}", flush=True
            )
            index = info["episodes"]
            params = dict(
                x=rng.uniform(0.30, 0.40),
                y=rng.uniform(-0.05, 0.05),
                damping=rng.uniform(0.004, 0.010),
                friction=rng.uniform(1, 1.6),
            )
            if realistic:
                params.update(
                    breakaway=scene.profile.breakaway_nm, drag=scene.profile.running_nm
                )
            scene.reset(**params)
            rows = []
            poses = []
            with TemporaryDirectory(dir=out) as tmp:
                folder = Path(tmp)
                for camera in CAMERAS:
                    (folder / camera).mkdir()

                def capture(env, phase):
                    i = len(rows)
                    row = dict(
                        episode_index=index,
                        frame_index=i,
                        timestamp=i / FPS,
                        phase=phase,
                        task=TASK,
                        turn_rad=float(env.d.joint("turn").qpos[0]),
                        lift_m=float(env.d.joint("lift").qpos[0]),
                        success=env.success,
                    )
                    row["observation.state"] = env.state.tolist()
                    row["action"] = env.d.ctrl.tolist()
                    if realistic:
                        row.update(
                            bottle_pose=env.d.joint("bottle_pose").qpos.tolist(),
                            released=env.released,
                            clear=env.clear,
                            cycle=env.cycles,
                        )
                    poses.append(env.d.qpos.copy())
                    rows.append(row)

                scene.record = capture
                if not scene.run_skill(TASK) or not rows[-1]["success"]:
                    continue
                # Only render accepted episodes. FK on a separate data object
                # leaves the dynamics and solver warm start untouched.
                view = mj.MjData(scene.m)
                for i, (row, pose) in enumerate(zip(rows, poses)):
                    view.qpos[:] = pose
                    mj.mj_forward(scene.m, view)
                    for camera in CAMERAS:
                        renderer.update_scene(view, camera=camera)
                        path = f"{camera}/{i:05}.jpg"
                        ok, buf = cv2.imencode(
                            ".jpg",
                            renderer.render()[:, :, ::-1],
                            [cv2.IMWRITE_JPEG_QUALITY, 94],
                        )
                        if not ok:
                            raise IOError(path)
                        (folder / path).write_bytes(buf.tobytes())
                        row["observation.images." + camera] = path
                table = pa.Table.from_pylist(rows)
                # Keep target precision for deterministic contact replay. The training loader casts to float32.
                for key, size in [("observation.state", 36), ("action", 26)]:
                    table = table.set_column(
                        table.schema.get_field_index(key),
                        key,
                        pa.array(
                            [r[key] for r in rows],
                            type=pa.list_(
                                pa.float64() if key == "action" else pa.float32(), size
                            ),
                        ),
                    )
                pq.write_table(table, folder / "frames.parquet", compression="zstd")
                save_json(
                    folder / "episode.json",
                    dict(
                        params=params,
                        diagnostics=scene.metrics() if realistic else None,
                        attempt=attempt,
                        frames=len(rows),
                        turn_rad=float(scene.d.joint("turn").qpos[0]),
                        lift_m=float(scene.d.joint("lift").qpos[0]),
                    ),
                )
                verify(folder, scene)
                folder.rename(out / f"episode_{index:06}")
            info.update(episodes=index + 1, attempts=attempt + 1)
            save_json(out / "info.json", info)
            if index + 1 == episodes:
                return
    raise RuntimeError(f"Only {info['episodes']} successful episodes")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--episodes", type=int, default=3)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out", type=Path, default=ROOT / "runs/revo2_transfer")
    parser.add_argument(
        "--profile", choices=("fixture", "transfer", "paced"), default="transfer"
    )
    parser.add_argument("--verify-only", action="store_true")
    parser.add_argument("--bottle", choices=("photo", "openarm"), default="photo")
    parser.add_argument(
        "--calibration", type=Path, help="BottleProfile JSON for new recordings"
    )
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    if args.verify_only:
        info = json.loads((args.out / "info.json").read_text())
        scene = make_scene(
            info.get("profile", "fixture"),
            info.get("bottle", "photo"),
            info.get("calibration"),
        )
        if not info["episodes"]:
            raise ValueError("empty dataset")
        for i in range(info["episodes"]):
            verify(args.out / f"episode_{i:06}", scene)
    else:
        if args.episodes < 1:
            parser.error("--episodes must be positive")
        calibration = (
            json.loads(args.calibration.read_text(encoding="utf-8-sig"))
            if args.calibration
            else None
        )
        collect(
            args.out,
            args.episodes,
            args.seed,
            args.bottle,
            args.profile,
            calibration,
            args.resume,
        )
