# Spatial Trajectory optimization

**Time-optimal racing line generation for autonomous vehicles.**

Our proposed optimization computes the raceling around a track given vehicle dynamic constraints. It represents the racing line as a closed-loop NURBS curve and uses CMA-ES to jointly optimize the control points, weights, and knot vectors — minimizing lap time while respecting collision, curvature, and dynamic limits.

Designed for small-scale autonomous racing platforms (F1Tenth), but applicable to any vehicle with a known occupancy grid map and dynamic parameters.

---

## Features

- Interactive GUI for drawing, fitting, and optimizing racing lines
- Automatic centerline generation from occupancy grid images
- NURBS-based raceline representation (closed-loop, C² continuous)
- CMA-ES optimizer with lap time objective and physics constraints
- Velocity profile visualization along the optimized path
- Export optimized racelines as JSON
- Pre-built track maps (F1 Austria, Levine, Operngasse 9, and more)

---

## Installation

```bash
pip install -e .
```

---

## Quick Start

Launch the GUI with a track map:

```bash
raceline-gui maps/f1_aut.png
```

Or with a custom configuration:

```bash
raceline-gui maps/f1_aut.png --config config/config.yaml
```

You can also run it directly as a module:

```bash
python -m spatial_trajopt_racing.gui maps/f1_aut.png
```

---

## GUI Workflow

The GUI shows the track map on the left and control buttons on the right.

**Drawing control points:**
- Left-click on the map to place control points
- Right-click near a point to delete it

**Buttons:**

| Button | Action |
|--------|--------|
| **Centerline** | Auto-generate control points from the track image using distance transform + skeletonization |
| **Spline** | Fit a cubic B-spline through the current control points (closed loop) |
| **Optimize** | Run CMA-ES optimization in the background; the raceline updates live every 50 iterations |
| **Clear** | Remove all points and curves |
| **Save JSON** | Export the optimized spline (control points, weights, knot vectors) to a JSON file |

**Typical workflow:**
1. Click **Centerline** to auto-detect a starting path, or click points manually
2. Click **Spline** to fit a curve through the points
3. Click **Optimize** to run the optimizer — the line turns color-coded by velocity as it improves
4. Click **Save JSON** to export the result

---

## Configuration

The optimizer is configured via a YAML file. Default values are shown below.

```yaml
vehicle:
  delta_max: 0.4189   # Max steering angle (rad)
  wheelbase: 0.325    # Wheelbase (m)
  v_max: 15.0         # Max velocity (m/s)
  a_max_long: 15.0    # Max longitudinal acceleration (m/s²)
  a_max_lat: 15.0     # Max lateral acceleration (m/s²)
  car_width: 0.25     # Half-width for collision checking (m)

nurbs:
  n_ctrl: 15          # Number of control points
  p: 3                # Spline degree (cubic)
  s_smooth: 0.1       # Initial smoothing factor
  u_eval: 250         # Evaluation points along the spline

optim:
  sigma_P: 0.55       # Initial std dev for control point perturbation
  sigma_W: 0.05       # Initial std dev for weight perturbation
  sigma_U: 0.0015     # Initial std dev for knot vector perturbation
  popsize: 45         # CMA-ES population size
  maxiter: 1000       # Max optimization iterations
  tolfun: 1.0e-4      # Fitness convergence tolerance
```

---

## Optimization Details

### Objective

Minimize lap time $T$ subject to:

- **Velocity:** $v \leq v_{\max}$
- **Lateral acceleration:** $|a_{\perp}| \leq a_{\perp,\text{max}}$ (determines cornering speed)
- **Longitudinal acceleration:** $|a_{\parallel}| \leq a_{\parallel,\text{max}}$ (braking/acceleration limits)

### Penalty Terms

- **Collision penalty** (weight $10^6$): Applied whenever the spline passes within $w_{\text{car}}$ meters of a wall
- **Curvature penalty** (weight $10^3$): Applied when curvature exceeds the vehicle's minimum turning radius $\dfrac{l_b}{\tan(\delta_{\max})}$

### Raceline Representation

The raceline is a closed-loop NURBS curve of degree 3. The optimizer simultaneously searches over:

- **Control point positions** $(x, y)$
- **Rational weights** (shape the curve toward or away from control points)
- **Internal knot vector values** (control the parameterization of the curve)

$C^2$ continuity at the loop closure is enforced analytically before each evaluation.

---

## Included Tracks

| Track | Description |
|-------|-------------|
| `f1_aut` | Formula 1 Austria |
| `levine` | Levine Hall indoor track |
| `Operngasse_9` | Operngasse 9, Vienna |
| `wall1` | Wall test track |

---



## Output Format

Saved JSON files contain the optimized NURBS parameters:

```json
{
  "control_points": [[x0, y0], [x1, y1], ...],
  "weights": [w0, w1, ...],
  "knot_vector": [u0, u1, ...]
}
```

These can be loaded with `splinepy` to reconstruct the full raceline and evaluate positions, derivatives, and curvature at any parameter value.

---


## Citation

If you use this work, please cite:

```bibtex
@article{wachter2026spatially,
  title={Spatially-Aware Adaptive Trajectory Optimization with Controller-Guided Feedback for Autonomous Racing},
  author={Wachter, Alexander and Willert, Alexander and Ecker, Marc-Philip and Hartl-Nesic, Christian},
  journal={arXiv preprint arXiv:2602.15642},
  year={2026}
}
```

---

## ROS Integration

A ROS node for deploying optimized racelines on a real vehicle is not yet publicly available. If you are interested, please open a [GitHub issue](../../issues).

---

## Credits

Track maps provided by the [CPS-TUWien](https://github.com/CPS-TUWien/f1tenth_maps).

---
## Automatic F1TENTH PGM/YAML to raceline CSV (new)

This repository now includes `scripts/generate_f1tenth_raceline.py`, which takes
**only** a ROS occupancy image, its matching YAML metadata, and a configuration.
You do not need to supply initial waypoints. The pipeline extracts a dominant
closed skeleton cycle, fits a periodic cubic spline, repairs sharp corners when
possible, optimizes a vehicle-limited lap-time estimate, and exports a verified
MPC waypoint CSV plus map visualizations. A map without a suitable closed
circuit fails clearly instead of guessing a path.

### Python and dependencies

The original package was designed around `splinepy` and `cma`, which are required
for the repository's native NURBS/CMA-ES backend. This addition also needs
`networkx` for closed-loop skeleton graph inspection. Use Python 3.10+ and install
into a dedicated virtual environment, independently of the ROS 2 Jazzy runtime:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e .
python -m pip install pytest
```

If `splinepy`/`cma` are unavailable but the other dependencies are installed,
run `--backend scipy` and install the basic dependencies individually. `auto`
selects the existing repository's native optimizer when **both** imports succeed;
otherwise it selects a SciPy periodic B-spline optimizer. The native backend
is integrated via the existing `RacelineOptim`, `NURBS`, `Config`, and callback
interfaces and uses the same JSON keys as the GUI. The SciPy fallback outputs
its actual periodic cubic spline parameters in a different, explicitly labeled
JSON schema. Both backend results receive the same geometry and speed checks.

### Command

The bundled example is `maps/race1.pgm` and `maps/race1.yaml`. To use a new SLAM
map, replace the command's two map filenames. No initial centerline is needed.

```bash
python scripts/generate_f1tenth_raceline.py \
  --map maps/race1.pgm \
  --yaml maps/race1.yaml \
  --config config/f1tenth_config.yaml \
  --output output
```

Options are `--backend auto|native|scipy`, `--iterations N`, `--spacing METRES`,
and `--max-velocity MPS`. For a quick non-optimized validation test use
`--backend scipy --iterations 0`; this still repairs/validates the initial
racing line, but performs no lap-time refinement. **The default is 150 iterations**.
To force native integration, pass `--backend native`; it errors clearly if the
optional optimizer dependencies are missing.

### Outputs

- `output/centerline.png` shows the automatically extracted skeleton cycle.
- `output/raceline.csv` contains exactly `x,y,yaw,velocity,curvature` in that
  order, with a configurable header. `x/y` are ROS map-frame metres, `yaw` is
  radians, `velocity` is metres per second, `curvature` is signed inverse metres.
- `output/raceline.png` overlays boundaries, skeleton cycle, optimized line,
  start/finish, and target speed on the original ROS map.
- `output/raceline.json` contains the native GUI NURBS JSON schema
  (`P`, `W`, `U`, `p`, `T`) when the native backend was used. In SciPy fallback
  it instead contains actual periodic spline `t`, `c`, and `k` data and a backend
  marker. A SciPy spline **must not** be loaded as a NURBS JSON.
- `output/validation.json` records which backend ran and measured safety metrics.

Positions are converted using the pixel-centre convention, image vertical
inversion, YAML resolution, XY origin and origin **yaw**. Trinary occupancy
thresholds and `negate` are honored. Unknown cells are treated as blocked.
The drivable region is the largest sufficiently large connected free component.
A closed skeleton is required; ambiguous large competing loops are rejected.

Speed limits use the maximum velocity, maximum lateral acceleration, steering
curvature bound `tan(delta_max)/wheelbase`, and periodic forward/backward passes
with separate maximum acceleration and braking magnitudes. These passes use the
kinematic relation `v_next² - v² = 2 a ds` and are a simplified speed-profile
model, not the exact full vehicle dynamics in the upstream optimizer. They do
not account for combined tire friction, slip, changing grip, actuator lag, or
uncertain pose.

Geometric map validation samples all edges at 0.025 m intervals and a 3×3 grid
across a configurable **rectangular** footprint (`car_length × car_width`),
with conservative Euclidean clearance. It validates the *provided map* and is
not a continuous swept-volume, localization, or real-world collision guarantee.
The configured width is the full width; the original upstream optimizer's
`car_width` field was used as a clearance distance, so this pipeline checks
the actual configured footprint itself instead of interpreting width as radius.

**Before driving the real car**, verify the map's scale, correct localizer map
frame, steering and speed limits, car dimensions, obstacles and surface grip;
start at low speed. Your MPC reader must consume the five-column format (or
adapt its reader); change `csv.header: false` if the MPC reader does not skip
CSV headers.

### Tests

```bash
python -m pytest -q tests/test_f1tenth_pipeline.py
```

Tests cover ROS metadata, unknown cells, map-to-world conversion with nonzero
yaw, closed-loop extraction and open-map rejection, C² periodic splines,
signed curvature, cyclic acceleration/braking, genuine PGM-to-CSV processing,
PNG generation and JSON spline replay, and rotated-map processing. The native
integration test runs only when **both** `splinepy` and `cma` are installed;
a skipped test does **not** indicate that CMA-ES was verified.

### Native F1TENTH optimizer robustness

The map-to-raceline native backend uses graded curvature/footprint penalties,
rejects nonpositive rational weights, and bounds arc-length and footprint sample
allocations before allocating arrays. CMA-ES no longer expands its search radius
on a flat invalid-candidate penalty. The exported line is the best candidate
that passed both export-spacing and finer footprint/kinematic validation.
`optim.seed` (default 42) makes the native search reproducible. `validation.json`
and `raceline.json` record completed iterations and convergence checkpoints.
The objective uses the same waypoint spacing and cyclic speed limits as export.
CMA-ES provides the best feasible solution found; it does not certify a global
minimum or a physical lap time.

From this directory, activate the existing environment and run:

```bash
. /home/zhenbang/sim_ws/.venv/bin/activate
python scripts/generate_f1tenth_raceline.py \
  --map maps/race1.pgm --yaml maps/race1.yaml \
  --config config/f1tenth_config.yaml --output output_cma \
  --backend native --iterations 500
python -m pytest -q tests/test_f1tenth_pipeline.py
```
