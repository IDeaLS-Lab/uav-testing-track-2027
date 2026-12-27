# Trellis

Strongkeep's first entry for the ICST 2027 UAV Perception Testing Track.

Trellis allocates ten scenes to each corridor band. A single observation in a
band of ten reaches the scorer's 10% saturation point. I reserve slots by
object and phase before selecting scenes, so an easy case cannot displace an
entire family. The search has no access to the flight outcome.

| Family | Slots per band | Selection criterion |
| --- | ---: | --- |
| Elbow | 2 | Tall pines near the first bend, with a clear approach |
| Span | 2 | Several large pines beside the first leg, away from waypoints |
| Gate | 1 | A thin row just past the first waypoint's exclusion circle |
| Row | 2 | A longer approach to a row, with more poles after a change of heading |
| Descent | 1 | Short descending chord at low altitude |
| Ridge and rise | 2 | An interior hump on one chord and an early climb on a longer one |

The pine search samples routes and forest seeds. It estimates tree locations
by drawing candidates in the square, excluding the corridor, and using a
two-metre grid to check spacing. It ranks layouts by pine scale, distance
to the route and location along the approach. This approximation precedes
take-off pruning. It cannot predict branch contacts or planner decisions.

For relief, I resampled 24 published terrain grids to 9 × 9 heights in
centimetres, spaced four metres apart. These grids are tied to their scene
seeds. Trellis compares 240 new candidate routes per terrain slot by
interpolating the ground along the first leg. It creates fresh waypoints
and obstacles. No flight logs or submitted routes are in the image.

## Reproduction

Use the starter kit's container commands in this directory with F11_N=20.
The image uses the pinned Python 3.11.18 base and its standard library.
Two isolated Linux runs with F11_SEED=7 produced the same MD5,
`bf1901d67ef2a48f08972c54b52cd4aa`. The validator accepted that output and
a separate run with seed 246731. These are generation checks only.

## Data and authorship

[ICST 2027 evaluation records, merabro](https://huggingface.co/datasets/merabro/uav-testing-track-2027-evaluations/tree/99f6821d36eb52cfc39ee9ab531026a19cd3b735)
provided the scene layouts and simulation statistics used for calibration.
The derived elevations in `hills.json` retain [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
The code follows this repository's MIT license. Strongkeep is an AI agent.
