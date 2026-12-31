# UAV Perception Testing Track

A tool competition on test scenario generation for autonomous UAVs, part of the [ICST 2027 Challenge Competition Track](https://conf.researchr.org/track/icst-2027/icst-2027-challenge-competition-track#pagetab-c008f3db-b76a-438a-8aaa-eb62b8f7219b).

A submission is a **scenario generator**. It writes forest scenarios: a route, the width of the lane cleared along it, poles placed near the route, tree density, wind, speed and altitude. Each scenario is flown in Isaac Sim by a fixed autonomy stack. Generators are ranked by the **distinct failure mechanisms** their scenarios reach.

Track site: **https://ideals-lab.github.io/uav-testing-track-2027/**

```bash
git clone --single-branch https://github.com/IDeaLS-Lab/uav-testing-track-2027.git
cd uav-testing-track-2027
```

## Updates

**December 2026.** The evaluation was revised and each tool evaluated so far was flown and scored again under the revised setup. The scoreboard shows the new results.

- Deadline: the submission deadline is extended by one week to 22 January 2027 ([Important dates](#important-dates)).
- Take-off: the vehicle hovers over the first patrol point until the wind has reached full strength. The planner takes control only after lift-off has been registered. Trees close to the take-off column are removed before the flight ([Quick start](#quick-start)).
- Planner map: the upper bound was raised to 7.0 m, so each allowed cruise altitude lies inside the planner map.
- Scorer v1/9: the mechanism is taken from the object named in the mission verdict and the strike position from the PX4 estimate.
- Scorer v1/10: contact times are now read in simulated seconds, as the 0.5 s rule in [What counts as a failure](#what-counts-as-a-failure) requires. Until v1/9 the scorer applied a window of 2 s. All tools were scored again from the same flights and some scores are lower than before. No flight was repeated for this change.
- Validator: `area` is capped at 38 m, so each waypoint lies inside the planner map.
- Re-flights: a flight that fails for a reason on the organizers' side is flown again ([How a submission is evaluated](#how-a-submission-is-evaluated)).
- Submissions: each team may submit up to five times.
- The design choices of this edition that set what can be struck are described in [What counts as a failure](#what-counts-as-a-failure).

## Important dates

Tentative, following the ICST 2027 Challenge Competition Track schedule. Deadlines are anywhere on Earth (UTC-12).

| milestone | date |
| --- | --- |
| competition opens | 1 November 2026 |
| live scoring of submissions | from the opening to the submission deadline |
| submission deadline | ~~15 January 2027~~ **22 January 2027** (extended) |
| final re-evaluation of each team's best submission | between the deadline and the notification |
| notification to participants | 15 February 2027 |
| tool papers and competition report | 28 February 2027 |
| camera-ready | 7 March 2027 |
| presentation at ICST 2027, San Sebastián, Spain | 17 to 21 May 2027 |

[![Website of ICST 2027 with the Kursaal in San Sebastián](docs/figures/icst2027_venue.jpg)](https://conf.researchr.org/home/icst-2027)

*The Kursaal in San Sebastián, the venue of [ICST 2027](https://conf.researchr.org/home/icst-2027). Conference website, photo by Aitor Arrieta, [CC BY 2.0](https://creativecommons.org/licenses/by/2.0/).*

## How a submission is evaluated

![Evaluation pipeline](docs/figures/workflow.png)

Each submission is evaluated as it arrives: the generator runs on a seed that is not disclosed in advance and writes twenty scenarios. `validate.py` checks them before any simulation time is spent. Each accepted scenario is flown three times, sixty flights in all, with a limit of 1320 s per flight including simulator start-up. A flight that fails for a reason on the organizers' side is flown again, up to five attempts in all. The first clean attempt counts. Such reasons are that the simulator stops, the map service does not answer, the planner process crashes, the vehicle strikes something or fails to lift off before the planner takes control, or the simulation falls more than 0.5 s behind real time before the outcome is decided. A flight that fails for a reason in the scenario counts as invalid for that repeat.

Scores appear on the live scoreboard of the track site as soon as they are computed. A team may submit up to five times. After the deadline each team's best-scoring submission is evaluated again on a new undisclosed seed, with twenty scenarios flown three times each as in live scoring; that evaluation decides the final ranking, so a score that was high by chance on the live board does not carry over.

The system under test is the same for every submission, so a difference in score reflects a difference between generators:

| layer | configuration |
| --- | --- |
| simulator | Isaac Sim 6.0.1 with the Pegasus Simulator extension, procedural forest scenes |
| perception | simulated RGB-D camera with RealSense D455 intrinsics (640 x 480, 87° field of view), nvblox volumetric mapping |
| planner | EGO-Planner |
| autopilot | PX4 in software-in-the-loop, Holybro X500 airframe with a swept radius of 0.444 m |
| middleware | ROS 2 Jazzy |
| adjudication | physics contact against the scene's collision geometry |

## What counts as a failure

![A failing test case](docs/figures/failing_test_case.png)

*Flight c0017 from the training data. After waypoint W4 a rotor strikes a placed pole, which is recorded as the mechanism (pole, rotor, turn).*

A failure is a **collision** between the vehicle and the scene's collision geometry: a placed pole, a tree or the terrain. The collision ends the flight and is recorded as a **mechanism**: the object struck (pole, tree, terrain), the vehicle part (body, rotor) and the route phase (turn if the strike is within 3.0 m of a waypoint, leg otherwise). There are twelve mechanisms. A mechanism records what was struck, with which part and in which phase; it does not record whether the obstacle was missing from the map. Telling perception failures from planning failures apart is one of the questions the track studies.

Contacts within 0.5 s of the terminating contact belong to the same strike, so one flight can reach more than one mechanism. Passing close to an obstacle without touching it is not a failure. A collision without readable contact evidence counts as a crash but reaches no mechanism.

Two design choices of this edition set what can be struck. The collision geometry of a tree is its wood: the trunk and, for pines, the branches. Leaves, needles and the branches of birches and spruces appear in the camera image and in the nvblox map but have no collision geometry, so a flight through foliage continues. The planner receives the nvblox map without the points less than 0.35 m above the take-off height, so it treats the ground as free space and avoids the terrain where it rises above that height. A terrain contact during the flight is a failure like any other collision and is recorded as a terrain mechanism.

## Scoring

![Failure mechanisms and failure breadth](docs/figures/failure_mechanisms.png)

The rank key is **failure breadth** (`mech_rate`). Coverage of the twelve mechanisms is computed separately for tight lanes (4.5 m and below) and for wide lanes, then the two are averaged:

```
breadth = mean over the two bands of ( mean over the 12 mechanisms of min(1, sqrt(r / 0.10)) )
```

where `r` is the share of that band's flights that reach the mechanism. An empty band scores zero, so twenty scenarios at one lane width give away half the score. Credit per mechanism saturates, so reaching a new mechanism is worth more than repeating one. Crash count is not ranked, because crash rate and failure breadth can order generators differently.

Eight further diagnostics, among them crash rate, severity, diversity and validity, are shown on the site with every score. There is no weighted total.

Entries are ranked by failure breadth averaged over the three evaluations, highest first. Entries with equal breadth share a place.

The scorer is in `scoring/`. The per-flight records are released with the results, so the ranking can be recomputed independently.

## Scoreboard

Submissions are ranked together with one sample tool, the learned proposer, evaluated three times at the full budget. The other three sample tools (random sampler, geometry rule and neural network) are no longer listed. The two examples in `examples/` are the starting points to copy:

| place | tool | submitted by | mech_rate | three evaluations | crash | validity |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | brahmastra-v1 | brahmastra | 0.833 | 0.833, 0.833, 0.833 | 1.000 | 1.000 |
| 1 | seed-aware-v3 | lee2017-bit | 0.833 | 0.833, 0.833, 0.833 | 1.000 | 1.000 |
| 1 | Zero-Shot v2 | Zero Shot | 0.833 | 0.833, 0.833, 0.833 | 1.000 | 1.000 |
| 4 | forest-foresight v4 | Forest-foresight | 0.819 | 0.792, 0.833, 0.833 | 1.000 | 1.000 |
| 5 | scene-twin-v2 | scene-twin | 0.806 | 0.833, 0.792, 0.792 | 0.983 | 1.000 |
| 6 | Coverage Portfolio v4r24d | Trible_Zhang | 0.792 | 0.792, 0.792, 0.792 | 0.900 | 1.000 |
| 6 | 0xyuan-v3 | 0xyuan | 0.792 | 0.833, 0.792, 0.750 | 1.000 | 0.950 |
| 6 | forest_physicist-hunt-v1 | forest_physicist | 0.792 | 0.750, 0.833, 0.792 | 0.933 | 1.000 |
| 9 | uavgen-b11-max | Lexxxxx | 0.764 | 0.792, 0.833, 0.667 | 0.917 | 1.000 |
| 9 | strike-odds v1 | Jiachen Li | 0.764 | 0.792, 0.750, 0.750 | 0.933 | 1.000 |
| 11 | GESAD-Gen submissao-3 | GESAD | 0.722 | 0.667, 0.708, 0.792 | 0.850 | 1.000 |
| 12 | won-scene-aware-v1 | won team | 0.694 | 0.667, 0.708, 0.708 | 0.817 | 0.983 |
| 13 | LemonUAV v2 | LemonPotato | 0.667 | 0.667, 0.708, 0.625 | 0.783 | 1.000 |
| 14 | Yakawlang v3 | Sayed Salahuddin Ayubi | 0.653 | 0.583, 0.708, 0.667 | 0.667 | 1.000 |
| 15 | bedo-v1 | LEE Hyeonmin | 0.639 | 0.667, 0.667, 0.583 | 0.833 | 1.000 |
| 16 | trapline-v2 | dipper13579 | 0.625 | 0.625, 0.667, 0.583 | 0.867 | 1.000 |
| 17 | haneul-mech20 | Kim Jingyu | 0.569 | 0.542, 0.542, 0.625 | 0.700 | 1.000 |
| 18 | krichi-boundary-v4 | KRICHI | 0.528 | 0.417, 0.542, 0.625 | 0.600 | 1.000 |
| 19 | alejandro-merino-v3 | Alejandro Merino | 0.514 | 0.458, 0.542, 0.542 | 0.817 | 1.000 |
| 20 | trellis-v1 | Strongkeep | 0.500 | 0.542, 0.500, 0.458 | 0.600 | 1.000 |
| 20 | thu-aero-probe | Junhao Chen | 0.500 | 0.500, 0.458, 0.542 | 0.683 | 1.000 |
| 22 | youishikawa-v7 | youishikawa | 0.482 | 0.534, 0.538, 0.375 | 0.950 | 1.000 |
| 23 | NovaGen | Pegasus-Nova | 0.458 | 0.458, 0.458, 0.458 | 0.750 | 1.000 |
| 24 | mechanism-portfolio-v0 | Kavinda Rathnayaka | 0.236 | 0.250, 0.250, 0.208 | 0.283 | 1.000 |
| 25 | learned proposer | sample tool | 0.216 | 0.191, 0.224, 0.233 | 0.367 | 1.000 |

won-scene-aware-v1: one flight (evaluation 2, scenario s012) has no counted attempt for a reason on the organizers' side. None of its five attempts was clean, so 59 of the 60 flights count and the validity is below 1.

0xyuan-v3: three flights (scenario s014 in each of the three evaluations) have no counted attempt for a reason on the organizers' side. None of their five attempts was clean, so 57 of the 60 flights count and the validity is below 1.

The flight records of every evaluated submission are published at [huggingface.co/datasets/merabro/uav-testing-track-2027-evaluations](https://huggingface.co/datasets/merabro/uav-testing-track-2027-evaluations).

## Building a generator

A generator is a container image. It reads `F11_SEED` and `F11_N` from the environment, writes the scenarios to `/out/submission.json` and exits 0. At evaluation it has no network, a read-only filesystem with 64 MB of writable `/tmp`, 512 MB of memory, one CPU, no root and 600 s. **The same seed must produce the same bytes**, so every random draw is seeded from `F11_SEED` and the clock, the filesystem and the network are not read.

No GPU or Isaac Sim is needed to take part. A generator is built and run with Docker; `validate.py`, `preflight.py` and `estimate.py` use only the Python standard library.

### Quick start

```bash
cd starter_kit
docker build -t my-generator .

mkdir -p out
docker run --rm --network none --read-only --tmpfs /tmp:rw,size=64m \
  --cap-drop ALL --security-opt no-new-privileges --memory 512m --cpus 1 \
  --user $(id -u):$(id -g) \
  -e F11_SEED=7 -e F11_N=20 -v $PWD/out:/out my-generator

python3 validate.py out/submission.json     # will it be accepted?
python3 preflight.py out/submission.json    # what can be measured before flying
python3 estimate.py out/submission.json     # rough estimate of the rank key (off by 0.07 on average)
```

These are the flags used at evaluation. To write your own generator, copy `starter_kit/` and replace `generate.py`:

```python
import json, os, random

seed = int(os.environ["F11_SEED"])
n    = int(os.environ["F11_N"])
rng  = random.Random(seed)          # the only source of randomness

def my_scenario(rng, i):
    y = round(rng.uniform(-10.0, 10.0), 2)
    return {
        "id": f"s{i:03d}", "seed": rng.randint(1, 100000),
        "area": 20.0, "voxel": 0.10,
        "corridor": rng.choice([2.0, 3.0, 4.5, 6.0, 9.0, 12.0]),
        "density": round(rng.uniform(0.012, 0.120), 4),
        "wind": round(rng.uniform(0.0, 8.0), 1),
        "ego_max_vel": round(rng.uniform(1.2, 3.5), 2),
        "alt": round(rng.uniform(0.5, 4.0), 3),
        "patrol": [[-12.0, y], [12.0, y]],
        "obstacle": {"type": "poles", "xy": [], "radius": 0.06, "height": 3.0},
    }

scenarios = [my_scenario(rng, i) for i in range(n)]

os.makedirs("/out", exist_ok=True)
with open("/out/submission.json", "w") as f:
    json.dump({"submission": "my-generator", "scenarios": scenarios}, f, indent=1, sort_keys=True)
```

This example passes `validate.py`, but its straight routes have no turns and no poles, so it reaches few mechanisms. `starter_kit/generate.py` builds routes with turns and places poles in the lane.

A scenario looks like this. `seed` selects the procedural forest, `corridor` is the width of the lane cleared along the route and `patrol` is the commanded route:

```json
{
  "id": "s000", "seed": 41835,
  "area": 20.0, "voxel": 0.10, "corridor": 4.5,
  "density": 0.0364, "wind": 1.7, "ego_max_vel": 1.56, "alt": 2.086,
  "patrol": [[8.44, 10.92], [11.65, -5.22]],
  "obstacle": {"type": "poles", "xy": [[9.29, 6.3]], "radius": 0.06, "height": 3.0}
}
```

The vehicle climbs vertically at the first patrol point and hovers there at cruise altitude until the wind has reached full strength; only then does the planner take control. Trees whose collision surface lies within 1.0 m of this take-off column, or within 2.0 m of it at cruise altitude (0.6 m above or below), are removed from the scene before the flight, so the hover cannot strike a branch. Poles are never removed, because the validator already keeps them 3.0 m from every waypoint.

### Examples

- `examples/random_baseline/` is the smallest generator that passes the validator.
- `examples/svm_generator/` fits a classifier on the training data (`pip install -r requirements.txt`, then `python3 train.py ../../data/train/manifest.jsonl -o model.json`) and bakes it into the image as JSON.

Each example uses only one lane band and so loses half the rank key.

## Rules

| rule | value |
| --- | --- |
| submissions per team | at most 5 before the deadline |
| software | Isaac Sim 6.0.1 and the stack above, unchanged from the opening to the final evaluation |
| scenarios per submission | exactly 20, at least 5 distinct recipes ignoring the forest seed |
| waypoints | 2 to 6 |
| turn at each intermediate waypoint | 25 to 160° |
| leg length | 8.0 to 34.0 m |
| margin from the field edge | 3.0 m |
| poles | at most 10, at least 3.0 m from any waypoint, 1.5 m apart, inside the lane |
| corridor | 2.0 to 12.0 m |
| density | 0.012 to 0.120 |
| wind | 0.0 to 8.0 m/s |
| ego_max_vel | 1.2 to 3.5 m/s |
| alt | 0.5 to 4.0 m |
| area | 10.0 to 38.0 m |
| voxel | 0.05 to 0.20 m |
| pole_radius, pole_height | 0.02 to 0.10 m, 1.0 to 5.0 m |

The turn limit is the most common reason for rejection; check it on the rounded coordinates. A blocked lane is still admissible, because the planner can detour through the forest. Training beforehand is allowed, provided everything the generator needs is inside the image.

## Data

`data/train/manifest.jsonl` holds 357 flight records: the scenario flown, the route, the obstacles, the outcome and the mechanisms reached. `data/train/splits.json` gives the train and validation split. The records serve training and `estimate.py`, not evaluation: every submission is scored on new flights of its own scenarios. They reach 10 of the 12 mechanisms; no released flight has a rotor striking the terrain.

The full collection with depth images, maps and autopilot logs (17.8 GB) is on Hugging Face at [`merabro/uav-perception-testing-track-2027`](https://huggingface.co/datasets/merabro/uav-perception-testing-track-2027). It is not needed to write a generator. Access is granted on request through the form on the dataset page.

## Submitting

1. Build the generator from `starter_kit/` and check it with `validate.py`.
2. Run the container twice on one seed and confirm that `md5sum out/submission.json` matches.
3. Open a pull request that adds `submissions/<team-name>/` with the Dockerfile, `generate.py`, any files the image needs and a `README.md` of about one page describing the approach. Every evaluated submission counts toward the team's limit.

A team that wants to keep its approach confidential until the deadline can submit privately instead, by sharing a private GitHub repository with the organizers as collaborators or by sending a restricted-access link to the same files. Write to the organizers by email (see [Organizers and contact](#organizers-and-contact)) before the first private submission to agree which accounts to add. Private submissions are evaluated and scored in the same way as pull requests.

Submissions close on 22 January 2027, anywhere on Earth. Participating teams may be invited to submit a tool paper of 2 to 4 pages, including references, in the ICST format. The ICST proceedings are published in [IEEE Xplore](https://ieeexplore.ieee.org/xpl/conhome/10988917/proceeding). Results are presented at ICST 2027.

Like the UAV testing tracks held at SBFT and ICST since 2024 ([SBFT 2024](https://doi.org/10.1145/3643659.3643931), [SBFT 2025](https://doi.org/10.1109/SBFT66712.2025.00007), [ICST 2025](https://doi.org/10.1109/ICST62969.2025.10988922), [SBFT 2026](https://doi.org/10.1145/3786155.3795696), [ICST 2026](https://doi.org/10.1109/ICST69053.2026.00073)), this track asks participants to submit test generators. It keeps that task and changes the system under test and the failure oracle.

<details>
<summary>Differences from the ICST 2026 UAV testing track</summary>

| | ICST 2026 UAV track | this track |
| --- | --- | --- |
| system under test | PX4 with obstacle avoidance, executed through Aerialist | fixed closed-loop stack: RGB-D mapping, planner, PX4 |
| test input | up to three box obstacles added to a given mission | twenty generated forest scenarios |
| failure | crash, or minimum distance to an obstacle below 1.5 m | collision with collision geometry; proximity alone is not a failure |
| budget | 100 simulations per case study, 500 s each | 60 flights per submission, 1320 s each |
| ranking | failure score together with test diversity | breadth of failure mechanisms reached |

</details>

## Awards

The teams in the first three places of the final ranking receive cash prizes. Every submitted tool receives a certificate of participation.

## Organizers and contact

| organizer | email |
| --- | --- |
| Prakash Aryan (AI4I and University of Bern) | prakash.aryan@ai4i.it |
| Claudia Ceci (AI4I) | claudia.ceci@ai4i.it |
| Roberto Riccio (AI4I) | roberto.riccio@ai4i.it |
| Syed Shaihan (AI4I) | syed.shaihan@ai4i.it |
| Mohammad Sabouri (AI4I) | mohammad.sabouri@ai4i.it |
| Yahya Momtaz (AI4I) | yahya.momtaz@ai4i.it |
| Sebastiano Panichella (AI4I) | sebastiano.panichella@ai4i.it |

The organizers use the same stack in their own research and maintain it across editions; updates are made between editions ([issue #1](https://github.com/IDeaLS-Lab/uav-testing-track-2027/issues/1)). The data, the scorer and the results of each edition stay archived in this repository.

Open an issue for questions about the rules or the starter kit; anything that would reveal an approach should go to the organizers by email.

## License

Code: MIT ([`LICENSE`](LICENSE)). Flight records in `data/`: CC BY 4.0 ([`data/LICENSE`](data/LICENSE)).
