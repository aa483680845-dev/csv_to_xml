# A02L-MP4-HT_defeature

CSV → MuJoCo MJCF conversion and loading scripts for the A02L-MP4-HT robot arm.

## Files

| File | Purpose |
|------|---------|
| `urdf/A02L-MP4-HT_defeature.csv` | Source link/joint/inertial data (from SolidWorks URDF exporter) |
| `urdf/A02L-MP4-HT_defeature.urdf` | Original URDF |
| `csv_to_mjcf.py` | Convert CSV → MJCF |
| `A02L-MP4-HT_defeature.xml` | Generated robot MJCF |
| `scene.xml` | Scene with floor / sky / lights / cameras, `<include>`s the robot |
| `load_model.py` | Load the MJCF, print info, run headless sim, or open the viewer |
| `meshes/` | STL mesh files referenced by the model |

## Setup on a new machine

Install [uv](https://docs.astral.sh/uv/) if you don't have it:

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

Then in this directory:

```bash
uv sync                 # core deps only (mujoco, numpy)
uv sync --extra render  # also install Pillow for --render-image
```

uv will:
1. Read `.python-version` and ensure Python 3.14 is installed (downloads it if needed).
2. Create `.venv/` and install dependencies pinned by `uv.lock` (once generated).

## Usage

```bash
# 1. Regenerate the robot MJCF from the CSV
uv run python csv_to_mjcf.py

# 2. Load the scene and open the interactive viewer
uv run python load_model.py

# 3. Print model summary (no GUI)
uv run python load_model.py --info

# 4. Headless simulation
uv run python load_model.py --headless --steps 5000

# 5. Offscreen render to PNG (needs `--extra render`)
uv run python load_model.py --render-image preview.png --camera iso

# 6. Use MuJoCo's official viewer directly
uv run python -m mujoco.viewer --mjcf=scene.xml
```

## Notes on conventions

- URDF `rpy` is **extrinsic XYZ** (`R = Rz(yaw) · Ry(pitch) · Rx(roll)`).
- MuJoCo's default `eulerseq` is `"xyz"` (intrinsic XYZ), which disagrees with URDF when two or more of (r, p, y) are nonzero.
- `csv_to_mjcf.py` emits `<compiler eulerseq="XYZ" ... />` so all `euler` attributes in the generated MJCF are interpreted as extrinsic XYZ, matching URDF exactly.
