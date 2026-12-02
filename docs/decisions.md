# Decision identifiers

Source comments and package documents refer to design decisions by ID. This file defines each
one that appears in the repository and states where it stands in the current code.

## D-01 — Phase count

The observation carries the task phase as a one-hot vector, so the number of phases fixes the
observation width and the policy's input shape. There are four phases, in one-hot order:
APPROACH, CONTACT, INSERT, SEATED. The count is a single constant (`kNumPhases`,
`kinova_lowlevel/PhaseDetector.hpp`), and the observation width is derived from it, never
written as a literal: 37 for observation v1, 39 with the two force channels of v2 (last
commanded `f_des` and `f_des` − measured normal force), which is what `kinova_py.insertion_env`
builds.

Transitions (`PhaseDetector`), with depth measured along task +z from the socket face, positive
into the socket; per plug, lead = longest − shortest prong and seat = longest prong:

| From → to | Condition |
|---|---|
| APPROACH → CONTACT | contact switch on for 5 cycles |
| CONTACT → INSERT | depth ≥ lead + 2.0 mm for 10 cycles |
| CONTACT → APPROACH | contact switch off for 50 cycles |
| INSERT → SEATED | depth ≥ seat − 1.0 mm for 200 cycles |
| INSERT → CONTACT | depth < lead + 1.5 mm for 10 cycles |

SEATED is absorbing, INSERT ignores the contact switch, and a non-finite depth leaves the phase
unchanged and resets the counters.

## D-07 — Safety filter method

`SafetyFilter` uses engineered clipping with logged interventions: the desired force, the
Cartesian velocity and the joint rates are each clipped where they first exist, and every clip
is counted. A control-barrier-function filter is the alternative; it would replace the clipping
behind the same `SafetyFilter` interface. Clipping is what the code implements.

## D-27 — Joint position limits in two places

The joint position limits are written twice: in `KinovaKinematics.cpp` and in the `SafetyBounds`
defaults (`SafetyFilter.hpp`). Both copies carry the same values: ±2.2515, ±2.5800 and
±2.0996 rad on joints 2, 4 and 6, and ±1e9 rad sentinels on the continuous joints 1, 3, 5
and 7, which never refuse. A single source for both copies does not exist yet. The MuJoCo model's
joint ranges (`kinova_sim`) are the `SafetyBounds` limits plus a 0.05 rad margin, so the
simulator's limit is a backstop and not the binding constraint. The difference of up to
0.0018 rad between `SafetyBounds` and the upstream Menagerie ranges on joints 2 and 4 is
accepted.

## D-28 — Joint position commands in low-level servoing

The 1 kHz loop commands joint **positions**, not joint velocities. Measured on the Gen3: in
velocity mode the arm coasts on a lost packet. Each position command is integrated from the
previous command, not from the measurement: `q_send += q̇ · dt`.
