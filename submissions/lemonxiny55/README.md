# lemonxiny55 — Physics-Targeted Dual-Band Scenario Generator (v1)

## Approach Overview

`lemonxiny55` is a zero-dependency, deterministic scenario generator designed directly around the track's ranking metric (`mech_rate`, macro-averaged across tight `<= 4.5 m` and wide `> 4.5 m` corridor bands over 12 failure mechanism cells). Rather than maximizing binary crash rate—which collapses samples into tight lanes and forfeits half of `mech_rate`—v1 explicitly allocates the 20-scenario budget as **10 tight + 10 wide** targeted slots, each engineered from empirical analysis of the 329 valid training flights (`data/train/manifest.jsonl`) and physical properties of the RGB-D / nvblox / EGO-Planner / PX4 stack.

### Key Physical Insights Driving the Portfolio
1. **Vertical mode separation (`alt`)**: Higher cruise altitudes (`3.0–3.8 m`) engage pine collision branches and avoid premature pole interception (`43%` tree-hit rate in tight lanes), mid-low altitudes (`1.3–2.0 m`) in narrow lanes maximize forced terrain strikes, and low altitudes (`0.55–1.05 m`) with extreme turns (`145°–158°`) trigger wide-band terrain strikes.
2. **Perceptual recall boundary (`pole_radius`, `voxel`) & centerline alignment**: Placing thin, tall poles (`r = 0.020–0.035 m`, `height >= 4.5 m`) directly on the route centerline (`d_route <= 0.05 m`) causes nvblox under-reconstruction and direct body+rotor co-occurring strikes. Slots include controlled A/B ablations on `voxel` (`0.10` vs `0.18–0.20 m`) and pole thickness.
3. **Turn-zone pinching (`d_wp = 3.06–3.45 m`)**: Because turn strikes are adjudicated within `3.0 m` of a waypoint while poles must clear waypoints by `>= 3.0 m`, placing centerline poles immediately outside each intermediate waypoint's `3.0 m` exclusion zone maximizes `pole/{body,rotor}/turn`.
4. **Wide-band forest breakthrough (`W6–W8`)**: Training wide-band flights (`corridor >= 6.0 m`, `free_lat_width >= 2.05 m`) rarely reached `tree/*` (`0.8%`). `W6–W8` target the lower boundary of the wide band (`corridor = 4.60–4.75 m`) with high density (`0.10–0.12`), high altitude (`3.0–3.8 m`), strong wind (`6.0–8.0 m/s`), fine mapping (`voxel = 0.08–0.10 m`), and **8–10 thick tall poles arranged in a 3-2-3(-2) staggered wall** that completely seals straight-line passage inside the lane, forcing EGO-Planner to detour into the surrounding forest.

## 20-Slot Allocation (`N = 20`)

| Slots | Band | Target Mechanisms | Core Configuration & A/B Group |
| --- | --- | --- | --- |
| `T1` | tight | `tree/{body,rotor}/{leg,turn}` | `cw=2.0`, `density=0.10–0.12`, `alt=3.0–3.8`, `wind=5.5–8.0`, 0 poles, sharp turns |
| `T2–T3` | tight | `tree/{body,rotor}/{leg,turn}` | `cw=2.0`, `alt=3.0–3.8`, 3–4 thick tall poles offset `0.25–0.55 m` to force swerve into trees |
| `T4–T5` | tight | `pole/{body,rotor}/leg` | `cw=3.8–4.5`, long legs, 5–7 thin tall centerline poles; A/B `voxel=0.10` (`T4`) vs `0.20` (`T5`) |
| `T6–T7` | tight | `pole/{body,rotor}/turn` | `cw=3.2–4.5`, sharp turns, 5–7 thin centerline turn-pinch poles; A/B `voxel=0.10` (`T6`) vs `0.18` (`T7`) |
| `T8–T9` | tight | `terrain/body/{turn,leg}` | `cw=2.0`, `alt=1.3–2.0`, `wind=5.5–8.0`, 4–6 thick poles squeezing `free_lat_width` to `0.08–0.25 m` |
| `T10` | tight | `terrain/{body,rotor}/*` | `cw=2.0`, ultra-low `alt=0.55–0.85`, `wind=5.5–8.0`, 2–3 thick poles |
| `W1–W3` | wide | `pole/{body,rotor}/leg` | `cw=5.5–8.5`, long legs, 6–9 thin centerline poles; A/B `voxel=0.10` (`W1`) vs `0.18–0.20` (`W2–W3`) |
| `W4–W5` | wide | `pole/{body,rotor}/turn` | `cw=4.8–6.0`, turn-pinch poles; A/B thin+`voxel=0.18` (`W4`) vs medium+`voxel=0.10` (`W5`) |
| `W6–W8` | wide | `tree/{body,rotor}/{leg,turn}` | `cw=4.60–4.75`, `alt=3.0–3.8`, `wind=6.0–8.0`, `voxel=0.08–0.10`, 8–10 pole staggered wall |
| `W9–W10` | wide | `terrain/{body,rotor}/*` | `cw=4.6–6.0`, extreme turns `145°–158°`, low `alt=0.55–1.05`; `W9` empirical, `W10` forced dive wall |

## Reproducibility & Usage

All randomness comes exclusively from `random.Random(int(F11_SEED))` using only Python standard-library modules. Coordinates are rounded before enforcing all leg, turn, margin, exclusion, and separation checks.

```bash
# Container build and sandboxed run (evaluation flags)
cd submissions/lemonxiny55
docker build -t lemonxiny55-gen .
mkdir -p out
docker run --rm --network none --read-only --tmpfs /tmp:rw,size=64m \
  --cap-drop ALL --security-opt no-new-privileges --memory 512m --cpus 1 \
  --user $(id -u):$(id -g) \
  -e F11_SEED=7 -e F11_N=20 -v "$PWD/out:/out" lemonxiny55-gen

# Local validation without Docker (F11_OUT overrides /out/submission.json)
F11_SEED=7 F11_N=20 F11_OUT=out/submission.json python3 generate.py
python3 ../../starter_kit/validate.py out/submission.json
python3 ../../starter_kit/preflight.py out/submission.json
python3 ../../starter_kit/estimate.py out/submission.json
```
