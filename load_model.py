#!/usr/bin/env python3
"""
load_model.py — Load the MuJoCo model and optionally launch the viewer.

Examples:
    # Print model summary only (no GUI)
    python load_model.py --info

    # Open the interactive viewer (default)
    python load_model.py

    # Run headless for N steps, print state at the end
    python load_model.py --headless --steps 2000

    # Render a single offscreen image to disk
    python load_model.py --render-image preview.png --camera iso

    # Load a different file
    python load_model.py --model A02L-MP4-HT_defeature.xml
"""

import argparse
import os
import sys
import time

import mujoco
import numpy as np


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MODEL = os.path.join(SCRIPT_DIR, "scene.xml")


# ---------- helpers ---------------------------------------------------------

def load_model(path):
    if not os.path.exists(path):
        sys.exit(f"Model file not found: {path}")
    model = mujoco.MjModel.from_xml_path(path)
    data = mujoco.MjData(model)
    return model, data


def print_summary(model):
    print(f"=== Model summary ===")
    print(f"  nq={model.nq}  nv={model.nv}  nu={model.nu}")
    print(f"  nbody={model.nbody}  njnt={model.njnt}  "
          f"ngeom={model.ngeom}  nmesh={model.nmesh}  ncam={model.ncam}")
    print(f"  timestep={model.opt.timestep}  gravity={tuple(model.opt.gravity)}")

    print("\n-- bodies --")
    for i in range(model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, i) or "<unnamed>"
        parent_id = model.body_parentid[i]
        parent = (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, parent_id)
                  if parent_id >= 0 else "world")
        print(f"  [{i:2d}] {name:15s} parent={parent:15s} mass={model.body_mass[i]:.4f}")

    print("\n-- joints --")
    jt_names = ["free", "ball", "slide", "hinge"]
    for i in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
        jtype = jt_names[model.jnt_type[i]]
        lo, hi = model.jnt_range[i]
        limited = "limited" if model.jnt_limited[i] else "free"
        print(f"  [{i}] {name:12s} type={jtype:5s} {limited} range=({lo:+.3f}, {hi:+.3f})")

    print("\n-- actuators --")
    for i in range(model.nu):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        lo, hi = model.actuator_ctrlrange[i]
        print(f"  [{i}] {name:20s} ctrlrange=({lo:+.1f}, {hi:+.1f})")

    print("\n-- cameras --")
    for i in range(model.ncam):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_CAMERA, i) or "<unnamed>"
        print(f"  [{i}] {name}")


def run_headless(model, data, steps):
    mujoco.mj_forward(model, data)
    t0 = time.perf_counter()
    for _ in range(steps):
        mujoco.mj_step(model, data)
    elapsed = time.perf_counter() - t0
    sim_time = steps * model.opt.timestep
    print(f"\n[headless] {steps} steps in {elapsed:.3f}s  "
          f"(sim={sim_time:.3f}s, RTF={sim_time/elapsed:.1f}x)")
    print(f"  qpos = {np.round(data.qpos, 4).tolist()}")
    print(f"  qvel max abs = {abs(data.qvel).max():.4e}")
    print(f"  |qfrc_constraint| max = {abs(data.qfrc_constraint).max():.4e}")


def render_image(model, data, out_path, camera, width, height):
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, width=width, height=height) as r:
        if camera:
            r.update_scene(data, camera=camera)
        else:
            r.update_scene(data)
        pixels = r.render()
    try:
        from PIL import Image
    except ImportError:
        sys.exit("Pillow is required for --render-image (pip install pillow)")
    Image.fromarray(pixels).save(out_path)
    print(f"[render] wrote {out_path} ({width}x{height}, camera={camera or 'free'})")


def launch_viewer(model, data):
    try:
        import mujoco.viewer as viewer
    except ImportError:
        sys.exit("mujoco.viewer not available — install mujoco>=2.3.3 with viewer support")
    print("Launching viewer. Close the window to exit.")
    viewer.launch(model, data)


# ---------- main ------------------------------------------------------------

def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", "-m", default=DEFAULT_MODEL,
                   help=f"Model XML path (default: {DEFAULT_MODEL})")
    p.add_argument("--info", action="store_true",
                   help="Print model summary and exit (no viewer)")
    p.add_argument("--headless", action="store_true",
                   help="Run simulation without GUI")
    p.add_argument("--steps", type=int, default=1000,
                   help="Number of steps for --headless (default 1000)")
    p.add_argument("--render-image", metavar="PATH",
                   help="Render a single frame to PATH (PNG) and exit")
    p.add_argument("--camera", default=None,
                   help="Camera name for --render-image (default: free camera)")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    args = p.parse_args()

    print(f"mujoco version: {mujoco.__version__}")
    print(f"Loading model: {args.model}")
    model, data = load_model(args.model)
    print("Model loaded OK.")

    if args.info or args.headless or args.render_image:
        print_summary(model)
        if args.render_image:
            render_image(model, data, args.render_image,
                         args.camera, args.width, args.height)
        if args.headless:
            run_headless(model, data, args.steps)
        return

    launch_viewer(model, data)


if __name__ == "__main__":
    main()
