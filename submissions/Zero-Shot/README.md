# Zero-Shot (v1)

A portfolio generator. Breadth counts twelve mechanisms in tight and in wide lanes, and each one is fully credited at 10 % of that band's flights. With ten scenarios per band, one flight that reaches a mechanism earns full credit for it. So each set of twenty is spread over the mechanisms, with scenarios that should strike the same thing in every flight and a second scenario as backup where there is room.

**In plain words**

- The scenarios were invented and tested in advance, offline; the container holds them as a library.
- `F11_SEED` selects which of them are sent: one of several sets of ten for each lane band, and the order.
- The public flight records of this track were used to learn what makes a flight fail (credit below).
- An AI assistant wrote most of the code and text and did most of the analysis (details below).

## Approach

1. **Learn.** We rebuild the scene of every published scenario and estimate, metre by metre along the route, the chance of striking a pole, a tree or the ground first, with which part, and near a waypoint or not. The model is always tested on teams it has not seen. For thirteen later entries the forecast of the previous model version was frozen before their flights were opened: its mean error on the score was 0.05.
2. **Fly offline.** A reduced simulator of our own runs the open-source EGO-Planner with simple models of the autopilot, camera map, trees and terrain. Its flights are one input of the model.
3. **Search.** New routes, forests and poles are drawn at random within ranges that led to repeatable failures, and the promising ones are flown in the simulator.
4. **Check.** A scenario is used only if model and simulator agree on the mechanism. In our reconstruction of the scene, every tree meant to be struck clears the take-off clearing by at least 7 cm.
5. **Choose.** Sets of ten are picked together, so that each scenario adds mechanisms the others may miss, judged over many plausible errors of the model. One of the ten tight-lane places goes to an exploratory scenario.
6. **Improve.** Later versions keep our own scenarios that struck reliably in the official flights and replace the others.

`generate.py` (standard library only) reads `library.json` and writes twenty scenarios, unchanged. All randomness comes from `random.Random(F11_SEED)`.

**Library of this version:** 31 scenarios, combined into 6 tight-lane and 6 wide-lane sets of ten that overlap; the seed picks one set per lane band. None of their forest numbers occurs in the public records, and the nearest published route is 3.7 m away at its farthest waypoint.

## Data credit

- *UAV Perception Testing Track 2027 evaluations*, flight records by the track organizers: [huggingface.co/datasets/merabro/uav-testing-track-2027-evaluations](https://huggingface.co/datasets/merabro/uav-testing-track-2027-evaluations), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). We turned them into tables to fit and test the model. No record is included here.
- [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) (ZJU FAST Lab, GPL-3.0), used only offline. None of its code is included here.

No scenario of another team is copied: routes, forests, poles and settings are our own. Single routes can resemble a published one in outline, as short routes do.

## Use of AI

An AI agent (Claude by Anthropic, run in Claude Code) did most of the technical work: it analysed the data, designed the method, created the scenarios, and wrote the code, the tests and this text. The entrant set the goal and the rules for the work and approves every submission. The generator itself contains no AI model and calls none.
