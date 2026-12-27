# yakawlang-portfolio-v3

Team: Sayed Salahuddin Ayubi (Ohlone College), solo entry. Third submission; tool name Yakawlang. v1 was PR #41 (failure breadth 0.361), v2 was PR #49 (0.528).

## What changed from v2

v2's own evaluation flights showed where its score was lost. In the tight band almost every scenario ended in a collision. In the wide band four of the ten scenarios reached the goal in all three evaluations: both tree-turn scenarios, the tree-leg scenario and one pole-turn scenario. Those were the only wide-band slots aimed at trees, so the wide band most likely reached few or none of the four tree cells.

v3 makes three changes:

1. **Separate slot lists per band.** The wide band no longer reuses the tight-band families.
2. **Wide-band tree families flown in the strongest legal conditions.** Wind 7.8-7.95 m/s, density 0.114-0.120, slow cruise (2.25-2.45 m/s). Three variants: cruise near the 4 m ceiling with one long leg and then short legs and sharp turns (two slots), cruise near the ceiling on three long legs (one slot), and cruise near 1.4 m (one slot). In the public evaluation records, flights in this region ended in a collision in most evaluations even in a 4.5 m lane.
3. **Pole families that crashed more reliably.** A coarse-map family (0.2 m voxel, six waypoints, 8-9 thin poles mid-leg and just past each turn) replaces pole-leg, which reached the goal in two of three tight-band evaluations. The wide band adds a second dense-pole family on a 0.1 m map. The wide lane is kept just above the cut, at 4.51-4.58 m instead of 4.52-4.72 m.

## Slots

| family | tight | wide | settings | target cells |
| --- | --- | --- | --- | --- |
| pole-coarse | 1 | 1 | 0.2 m voxel, 6 waypoints, 8-9 poles r 0.021-0.024 m mid-leg and 3.1 m past each turn | pole / body, rotor |
| pole-dense | | 1 | 0.1 m voxel, 6 waypoints, 9 poles r 0.025-0.027 m, sparse forest | pole / body, rotor |
| pole-high | 1 | | one thin pole mid-leg on each leg, 3.4-3.7 m fast cruise | pole / leg |
| pole-turn | 2 | 1 | poles 3.07-3.15 m from each interior waypoint, 90-140 degree turns | pole / turn |
| pole-low | 1 | 1 | 0.54-0.60 m cruise in still air, three 1.2 m poles past the start | pole, terrain / turn |
| tree-leg | 1 | | dense forest, 6.4-7.0 m/s wind, high fast cruise, shallow turns | tree / leg |
| tree-turn | 2 | | dense forest, 6.3-7.9 m/s wind, high cruise, sharp turns | tree / turn |
| tree-gust-turn | | 2 | near-ceiling cruise, one 18.5-20 m leg then 8-12.5 m legs, 95-145 degree turns | tree / turn, leg |
| tree-gust-long | | 1 | near-ceiling cruise, three 21-27 m legs | tree / leg |
| tree-gust-low | | 1 | 1.35-1.48 m cruise, five waypoints | tree / body |
| terrain-leg | 1 | 1 | 0.55-0.65 m cruise, 6-6.8 m/s wind, long legs | terrain / leg |
| terrain-turn | 1 | 1 | 0.52-0.57 m cruise, still air, short legs and many turns | terrain / turn |

The tight-band families are the v2 families that crashed in every or nearly every evaluation, with the tight lane at 2.0-2.2 m for the tree families and 3.0-4.45 m for the others. No released or evaluated flight has reached terrain / rotor, so no slot is spent on it.

The 20 scenarios alternate tight and wide. The order of each band's ten slots is shuffled by the seed, so each band gets every one of its slots once. Routes are grown leg by leg and checked against every validator bound on the rounded coordinates. Poles keep at least 3.04 m from every waypoint, 1.55 m from each other and stay inside the lane.

All randomness comes from `random.Random(F11_SEED)`; the same seed gives byte-identical output. Standard library only.

## How the families were chosen

From v2's three evaluations (which scenarios reached the goal) and the public evaluation records (CC BY 4.0) of the December re-run: which parameter regions ended in a collision in a lane just above 4.5 m. The families are parameter ranges generated afresh from the seed; no scenario of another team is reused.

## Local checks

- `validate.py`: OK on 20 seeds (1, 2, 3, 7, 9, 11, 13, 17, 21, 42, 99, 123, 999, 2027, 4242, 31337, 65536, 77777, 100000, 123456).
- 400 seeds: no route failure; each family places its intended number of poles.
- Same seed twice: byte-identical output. Runs in well under a second.
