# yakawlang-portfolio-v4

Team: Sayed Salahuddin Ayubi (Ohlone College), solo entry. Fourth submission; tool name Yakawlang. v1 was PR #41 (failure breadth 0.361), v2 was PR #49 (0.528), v3 was PR #56 (0.653).

## What changed from v3

v3's evaluation flights show two kinds of loss.

**Slots that reached the goal.** The scenarios are the same in all three evaluations, so a slot that reached the goal every time adds nothing to either band. Six of v3's twenty slots reached the goal in all or most evaluations: tight terrain-turn (3 of 3), tight pole-coarse (3 of 3), one of the two tight pole-turn slots (2 of 3), wide pole-dense (3 of 3), wide pole-turn (3 of 3) and one of the two wide tree-gust-turn slots (3 of 3).

**Cells that no slot reached.** The COLLISION verdicts in `f10.log` show what each crash struck. The tight band reached pole/rotor, tree/body, tree/rotor and terrain/body. The wide band reached pole/rotor, tree/body and terrain/body. Neither band reached pole/body, and the wide band reached no tree/rotor.

v4 replaces the six weak slots with families aimed at the missing cells:

1. **pole-body-leg and pole-body-turn (both bands).** In the released training flights, a pole whose top lies within about 0.25 m of the cruise altitude gave a pole/body strike in 8 of 32 flights, against about 1 in 20 at other heights. The body meets the pole top while the rotor discs pass above it. Both families set the pole height to the cruise altitude plus -0.12 to +0.08 m, use thin poles (r 0.021-0.025 m) on the route line, a 0.2 m map voxel, light wind for a steady altitude and a 1.8-2.6 m cruise away from the terrain. The leg family puts three poles on each of three legs at 30, 50 and 70 percent. The turn family puts one pole 3.09-3.17 m past each of five waypoints, so the vehicle meets it inside the 3.0 m turn radius; a route is drawn again until all five poles are admissible.
2. **tree-gust-mid (wide).** The same weather as v3's gust families (wind 7.8-7.95 m/s, density 0.114-0.120) at a 2.4-3.0 m cruise and 2.9-3.3 m/s. v3's near-ceiling gust families struck trees with the body and its 1.4 m family struck the terrain; tree/rotor in the tight band came from mid-to-high cruise.
3. **terrain-gust-turn (tight).** Replaces the still-air 0.55 m terrain-turn family, which reached the goal in every evaluation, with a 1.30-1.48 m cruise in near-8 m/s wind, dense forest, six waypoints and 110-150 degree turns. This is the region where terrain/body/turn appears in the training records and where v3's wide 1.4 m family struck terrain.

## Slots

| family | tight | wide | target cells |
| --- | --- | --- | --- |
| pole-coarse | | 1 | pole / rotor |
| pole-high | 1 | | pole / rotor, leg |
| pole-turn | 1 | | pole / rotor, turn |
| pole-low | 1 | 1 | pole / rotor, turn |
| pole-body-leg | 1 | 1 | pole / body, leg |
| pole-body-turn | 1 | 1 | pole / body, turn |
| tree-leg | 1 | | tree / leg |
| tree-turn | 2 | | tree / rotor, turn |
| tree-gust-turn | | 1 | tree / body, turn |
| tree-gust-long | | 1 | tree / body, leg |
| tree-gust-low | | 1 | terrain, tree / body |
| tree-gust-mid | | 1 | tree / rotor |
| terrain-leg | 1 | 1 | terrain / body, leg |
| terrain-turn | | 1 | terrain / body, turn |
| terrain-gust-turn | 1 | | terrain / body, turn |

The wide lane stays at 4.51-4.58 m. No released or evaluated flight has reached terrain/rotor, so no slot is spent on it.

The 20 scenarios alternate tight and wide. The order of each band's ten slots is shuffled by the seed, so each band gets every one of its slots once. Routes are grown leg by leg and checked against every validator bound on the rounded coordinates. Poles keep at least 3.04 m from every waypoint, 1.55 m from each other and stay inside the lane.

All randomness comes from `random.Random(F11_SEED)`; the same seed gives byte-identical output. Standard library only.

## How the families were chosen

From v3's three evaluations (which scenarios reached the goal, and the object and vehicle part named in each COLLISION verdict) and the released training records (CC BY 4.0). The families are parameter ranges generated afresh from the seed; no scenario of another team is reused.

## Local checks

- `validate.py`: OK on 20 seeds (1, 2, 3, 7, 9, 11, 13, 17, 21, 42, 99, 123, 999, 2027, 4242, 31337, 65536, 77777, 100000, 123456).
- 400 seeds: no route failure; pole-body-leg always places 9 poles and pole-body-turn always places 5.
- Same seed twice: byte-identical output. Runs in about 0.03 s.
