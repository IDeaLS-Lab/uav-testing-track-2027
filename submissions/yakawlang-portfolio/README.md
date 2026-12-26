# yakawlang-portfolio-v1

Team: Sayed Salahuddin Ayubi (Ohlone College), solo entry.

## Approach

The rank key averages mechanism coverage over the tight band (corridor ≤ 4.5 m) and the wide band, so the generator always fills both: the 20 slots alternate tight and wide, 10 each.

Inside each band, slots go to four recipe families. Each family is aimed at failure mechanisms that the released training flights tie to specific settings:

| family | settings | target |
| --- | --- | --- |
| pole-leg | poles on the centre line at 35/55/75 % of each leg, altitude 1.2–2.0 m, speed 2.6–3.5 m/s | pole strikes on legs (rotor and body) |
| pole-turn | 4–6 waypoints with sharp turns (90–155°), poles 3.3 m from each waypoint, just past the exclusion radius | pole strikes in the turn phase |
| tree | lane 2–6 m, density 0.075–0.12, altitude 2.6–3.6 m, wind 4.5–7 m/s | tree strikes, rotor and body, legs and turns |
| terrain | altitude 0.5–1.0 m, wind 4–6.5 m/s, many sharp turns | terrain strikes, including the rotor/terrain cell no released flight reaches |

Routes are grown leg by leg (10–18 m legs) with the turn drawn from the family's range, and are checked against every validator bound on the rounded coordinates before use. Poles keep a 3.05 m margin from waypoints and 1.55 m from each other.

All randomness comes from `random.Random(F11_SEED)`; the same seed gives byte-identical output. Standard library only.

## Local checks

- `validate.py`: OK on seeds 7, 123 and 999.
- `estimate.py`: estimated rank key 0.36–0.38 (reference generators 0.29–0.36), 7 mechanism cells reached in most draws.
