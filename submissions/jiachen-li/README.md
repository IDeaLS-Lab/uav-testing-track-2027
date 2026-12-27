# strike-odds v1

Team: Jiachen Li (The University of Texas at Austin), solo.

The forest and the ground of a scene are functions of its seed. This generator computes both before it chooses a scene, estimates which obstacle the vehicle will hit first, and keeps the scenes with the best odds for the failure it wants.

## Plan

The twenty scenarios alternate between a tight lane (at most 4.5 m) and a wide lane (just above 4.5 m). Each band gets the same ten slots:

| slots per band | target | scene |
| ---: | --- | --- |
| 1 | pole, turn | 3.55 to 3.7 m altitude, full speed, one thin 5 m pole on the centre line 3.07 to 3.15 m after take-off |
| 2 | pole, leg | the same with the pole at 3.5 to 3.75 m |
| 1 | ground, turn | 0.57 to 0.60 m altitude, almost no wind, three 1 m poles at 3.1, 5.1 and 7.1 m; the vehicle sinks while it reacts to the first |
| 1 | ground, leg | the same altitude, wind above 6 m/s, two 5 m poles from about 8 m on |
| 3 | tree, turn | no poles, dense forest, 4 to 6 waypoints |
| 2 | tree, leg | no poles, dense forest, 3 or 4 waypoints |

A pole scene is rejected if a tree is likely to be hit before the pole. A ground scene is kept only if the first 12 m are nearly level, so that the clearance stays between 0.48 and 0.72 m.

## Odds of a tree strike

For every tree within 3 m of the centre line, a logistic model gives the chance of a strike once the vehicle gets there. Its inputs are the species, how far the branches reach over the centre line, the position before or after a turn and on its inner or outer side, lane band, altitude, wind and speed. Following the route from tree to tree gives the chance that the first strike of the flight happens near a waypoint and the chance that it happens on a leg. Each tree slot draws 300 scenes (1200 in a wide lane) and keeps the best one. Pines matter most: they account for 85 % of the tree strikes used for the fit.

The model has 17 coefficients, written out in `generate.py`. It was fitted to 1055 published flights. On the 545 of them without poles, with whole scenes held out in five folds, the predicted and observed frequencies agree well enough to rank scenes:

| predicted chance | tight, turn | tight, leg | wide, turn | wide, leg |
| --- | ---: | ---: | ---: | ---: |
| below 0.2 | 0.10 | 0.18 | 0.06 | 0.12 |
| 0.2 to 0.4 | 0.19 | 0.29 | 0.27 | 0.23 |
| 0.4 to 0.6 | 0.36 | 0.62 | 0.55 | 0.58 |
| 0.6 to 0.8 | 0.71 | 0.61 | 0.78 | 0.70 |
| above 0.8 | 0.78 | 0.85 | no scenes | 0.94 |

The scenes the generator keeps have a mean predicted chance of 0.86 (tight, turn), 0.96 (tight, leg), 0.64 (wide, turn) and 0.83 (wide, leg). They are the best of many, so the flown rates will probably be somewhat lower.

## Data and prior work

The fit, the scene reconstruction and the pole and ground settings rest on the [published evaluation flights](https://huggingface.co/datasets/merabro/uav-testing-track-2027-evaluations) (CC BY 4.0), which include the flights of other teams. Their records showed which altitudes, winds and pole distances produce each failure. No scenario was copied; routes, seeds and values are drawn anew from `F11_SEED`.

## Checks and limits

The image needs only the Python standard library. Two runs per seed in the offline container gave identical files for seeds 7, 100 and 2027, in about 70 s on one CPU. `validate.py` accepted every batch tried. The scenarios have not been flown in Isaac Sim. No published flight has struck the ground with a rotor, and this generator does not aim for it, so ten of the twelve mechanisms per band are its ceiling.

The code and this text were written and tested with the AI assistant Claude (Anthropic).
