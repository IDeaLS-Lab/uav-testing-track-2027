# thu-aero-probe

Physics-guided, multi-mechanism 3D UAV adversarial scenario generator for the **IEEE ICST 2027 UAV Perception Testing Track** (`IDeaLS-Lab/uav-testing-track-2027`).

- **Author:** Junhao Chen (`@yisuanwang`), Tsinghua Shenzhen International Graduate School (SIGS), Tsinghua University
- **Contact:** `junhao-c24@mails.tsinghua.edu.cn` · https://yisuanwang.github.io/
- **License:** MIT

---

## 1. Empirical Diagnosis & Physical Motivation

Analysis of the 357 released flights (`data/train/manifest.jsonl`, 329 valid and admissible) together with the evaluation stack (`Isaac Sim 6.0.1 + RealSense D455 + nvblox + EGO-Planner + PX4 Holybro X500`, swept radius `0.444 m`) exposes four structural drivers of failure-mechanism breadth (`mech_rate`):

1. **Band-Stratified Saturation (`BAND_CUT = 4.5 m`, `SAT_RATE = 0.10`):** With 20 scenarios per submission, splitting **exactly 10 tight (`<= 4.5 m`) and 10 wide (`> 4.5 m`)** ensures a single mechanism hit in a band reaches `r = 1/10 = 0.10` (full unit credit). Allocating unequal counts forfeits saturation on single hits in the larger band.
2. **Perception Blind Spots in nvblox:** Coarse volumetric resolution (`voxel = 0.20 m`) paired with ultra-thin poles (`radius = 0.020–0.024 m`, width `1/4–1/5` of a voxel) sharply suppresses obstacle recall. Under calm wind (`0.0–0.5 m/s`) and high cruise speed (`3.42–3.50 m/s`), the UAV flies straight through centerline poles (`lateral offset = 0.00 m`), causing co-occurring `pole/body` and `pole/rotor` impacts within the `0.5 s` scoring window.
3. **Canopy Overhang & Crosswind/Tailwind Aerodynamics:** Tree collision rates rise sharply at high cruise altitudes (`alt = 3.80–4.00 m`, where pine branches protrude into cleared corridors), high forest densities (`0.106–0.115 trees/m²`), and strong `+X` wind (`7.4–8.0 m/s`). Removing poles (`n_poles = 0`) on tree-targeting scenarios prevents premature pole termination, while placing wide-band corridors just above the cut (`4.51–4.60 m`) preserves tree-canopy reachability across arbitrary forest seeds.
4. **Terrain Filtering & Low-Altitude Kinetic Flip (`terrain/body` and `terrain/rotor`):** Because nvblox strips ground points below `takeoff_z + 0.35 m`, rolling forest topography (`~0.8–1.3 m` peak-to-trough elevation change) is invisible to EGO-Planner during low-altitude flight (`alt = 0.505–0.570 m`). Furthermore, a dead-center thin-pole collision at `alt = 0.515–0.555 m` and `ego_max_vel ≈ 3.0 m/s` imparts a rapid pitch-over torque that flips the airframe rotors into the ground within `< 0.45 s` (`<= 0.50 s` attribution window), directly probing the under-explored `terrain/rotor/leg` and `terrain/rotor/turn` mechanisms while simultaneously guaranteeing `pole/body` and `pole/rotor` coverage.

---

## 2. Portfolio Architecture (10 Archetypes × 2 Bands = 20 Scenarios)

For any seed `F11_SEED`, `generate.py` deterministically constructs 20 distinct, seed-generalizing recipes (10 tight, 10 wide) using only the Python standard library (`random.Random(F11_SEED)`):

| Slot / Band | Target Mechanisms | Key Physics & Geometry |
| :--- | :--- | :--- |
| `pole_leg_pure` | `pole/body/leg`, `pole/rotor/leg` | `voxel=0.20`, `r=0.020–0.023 m`, `h=4.7–5.0 m`, `alt=2.2–2.85 m`, `vel=3.42–3.50`, calm wind; 6–7 dead-center/micro-staggered mid-leg poles (`d_wp >= 4.55 m`). |
| `pole_leg_flip` | `pole/body+rotor/leg` + **`terrain/rotor/leg`** | Low-altitude kinetic flip (`alt=0.515–0.555 m`, `vel=2.96–3.12`, `h=1.12–1.30 m`, `voxel=0.20`, `r=0.020–0.023 m`), tailwind `+X` leg 0, mid-leg poles (`d_wp >= 4.55 m`). |
| `pole_turn_pure` | `pole/body/turn`, `pole/rotor/turn` | `voxel=0.20`, `r=0.020–0.023 m`, `h=4.7–5.0 m`, `alt=2.45–3.25 m`, `vel=3.42–3.50`; dead-center poles at `3.08 m` from waypoints (`contact <= 2.65 m <= 3.0 m` = `turn`) after `110°–148°` turns, keeping `W0` open. |
| `pole_turn_flip` | `pole/body+rotor/turn` + **`terrain/rotor/turn`** | Low-altitude kinetic flip (`alt=0.515–0.548 m`, `vel=2.92–3.06`, `h=1.15–1.30 m`, `voxel=0.20`), dead-center pole at `3.09 m` from `W0` plus waypoint-boundary backups. |
| `tree_leg_a`, `tree_leg_b` | `tree/body/leg`, `tree/rotor/leg` | `n_poles=0`, `corridor=2.00–2.10` (tight) / `4.51–4.59` (wide), `density=0.106–0.115`, `alt=3.82–4.00 m`, `wind=7.35–8.00 m/s`, long North–South legs (`18.5–27.5 m`, perpendicular to `+X` wind, `~75%` leg arc length). |
| `tree_turn_a`, `tree_turn_b` | `tree/body/turn`, `tree/rotor/turn` | `n_poles=0`, `corridor=2.00–2.14` (tight) / `4.51–4.60` (wide), `density=0.106–0.115`, `alt=3.80–4.00 m`, `wind=7.40–8.00 m/s`, 6-waypoint short-leg (`8.5–11.4 m`) `120°–155°` East-pointing hairpin sawtooth. |
| `terrain_leg` | `terrain/body/leg` | `n_poles=0`, `alt=0.505–0.540 m`, `vel=3.22–3.46`, `wind=4.8–7.1 m/s`, 4-waypoint `24–33 m` four-quadrant sweep starting into `-X` headwind (`~79%` leg arc length). |
| `terrain_turn` | `terrain/body/turn` | `alt=0.525–0.570 m`, `vel=3.42–3.50`, `wind=0.0–0.25 m/s`, 5-waypoint sharp-turn route (`125°–154°`) with low poles (`h=1.01–1.07 m`) starting `3.10 m` ahead of `W0` to induce low-altitude B-spline departure dive into the stripped ground layer. |

Every emitted scenario is verified on rounded JSON coordinates before writing against all schema, corridor, leg-length, turn-angle, pole-spacing, waypoint-exclusion, and uniqueness constraints.

---

## 3. Build, Determinism & Verification

```bash
docker build -t thu-aero-probe .
mkdir -p out
docker run --rm --network none --read-only --tmpfs /tmp:rw,size=64m \
  --cap-drop ALL --security-opt no-new-privileges --memory 512m --cpus 1 \
  --user $(id -u):$(id -g) \
  -e F11_SEED=7 -e F11_N=20 -v "$PWD/out:/out" thu-aero-probe
```

Local verification across the official competition toolchain (`f11_validate.py`, `preflight.py`, `estimate.py`, 5 seeds `{0, 7, 42, 123, 2027}` plus 100-seed stress suite `0..99`):

| Generator | Validator | Tight / Wide | `input_div` | `estimate.py` rank key | `estimate.py` crash |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `random_baseline` | 5/5 | 0 / 20 | 0.239 | `0.139 ± 0.006` | 0.24 |
| `starter_kit` | 5/5 | 9 / 11 | 0.582 | `0.331 ± 0.029` | 0.44 |
| `svm_generator` | 5/5 | 20 / 0 | 0.381 | `0.296 ± 0.004` | 0.70 |
| **`thu-aero-probe`** | **100/100** | **10 / 10** | **0.630** | **`0.360 ± 0.007`** | **0.49** |

- **Sandbox runtime:** `1.18 s` wall clock (Python generation `< 0.05 s`, RAM `< 25 MB`, image size `125 MB`, zero network/pip dependencies).
- **Reproducibility:** `5/5` seeds and repeated sandbox Docker runs confirmed byte-identical via `md5sum`.
