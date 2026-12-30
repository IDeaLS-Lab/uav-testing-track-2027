# Zero-Shot (v2)

A portfolio generator. With ten scenarios per lane band, one flight that reaches a mechanism earns full credit for it. So each set of twenty is spread over the mechanisms, with scenarios that should strike the same thing in every flight, and backups where there is room.

**In plain words**

- The scenarios were invented and tested in advance, offline; the container holds them as a library.
- `F11_SEED` selects which of them are sent: one of several sets of ten for each lane band, and the order. The sets share most of their scenarios.
- Scenarios that struck their target reliably in the evaluation of our first version were kept unchanged; the others were replaced.
- The public flight records of this track were used to learn what makes a flight fail (credit below).

## Approach

1. **Learn.** A model estimates from forest, route and settings how likely a flight strikes a pole, a tree or the ground first, with which part, and near a waypoint or not. It is fitted to the public records and tested on teams left out of the fit. For our first version it forecast 0.79 before the flights; the score was 0.82.
2. **Fly offline.** A reduced simulator of our own runs the open-source EGO-Planner with simple models of the autopilot, the camera map, trees and ground. Its flights are one input of the model.
3. **Search.** Routes, forests and poles are drawn at random within ranges that led to repeatable failures, and the promising ones are flown in the simulator.
4. **Body and rotor.** In the first evaluation two of our tree scenarios were struck by a rotor in all three flights but by the body in only one. The new tree scenarios were chosen with a geometric forecast of which parts touch the tree. When this forecast says that both parts touch, public flights nearly always agree; when it says that one part misses, it is often wrong.
5. **Choose.** Sets of ten are picked together, so that each scenario covers mechanisms the others may miss.

`generate.py` (standard library only) reads `library.json` and writes twenty scenarios, unchanged. All randomness comes from `random.Random(F11_SEED)`.

**Library of this version:** 26 scenarios, combined into 6 tight-lane and 6 wide-lane sets of ten that overlap; the seed picks one set per lane band. None shares a forest number with the 980 scenarios of the 49 published entries of other teams or with the 357 public training flights. The nearest published route with the same number of waypoints lies 3.7 m from ours at its farthest waypoint; for four or more waypoints the closest pair still differs by 1.7 m after shifting, turning, mirroring or reversing it for the best fit. Short routes of two or three waypoints can match a published one after shifting and turning, and some start settings (height, speed, wind, distance of the first pole) lie close to published ones, because they come from ranges that worked in the public records.

## Data credit

- *UAV Perception Testing Track 2027 evaluations*, flight records by the track organizers: [huggingface.co/datasets/merabro/uav-testing-track-2027-evaluations](https://huggingface.co/datasets/merabro/uav-testing-track-2027-evaluations), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). We turned them into tables to fit and test the model. No record is included here.
- The 357 training flights in the [track repository](https://github.com/IDeaLS-Lab/uav-testing-track-2027), by the same organizers, also CC BY 4.0, used in some experiments and for the comparison above.
- [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) (ZJU FAST Lab, GPL-3.0), used only offline. None of its code is included here.

No scenario of another team is copied; the routes, forests, poles and settings are our own.
