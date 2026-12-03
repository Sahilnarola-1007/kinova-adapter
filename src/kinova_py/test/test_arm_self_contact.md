# test_arm_self_contact

## Goal

Prove that no two bodies of the simulated arm touch each other when it holds the tool-down
pose. A contact inside the arm is a constraint force the real Gen3 does not have; it loads
the joints and can hide in every closed-loop result.

## Why it can happen

MuJoCo skips contacts between a parent body and its child, unless the parent is the world.
`base_link` has no joint, so MuJoCo welds it to the world, and the skip does not apply to
`base_link` and `shoulder_link`. Their meshes overlap by about 12 mm. kinova_sim's
`gen3.xml` therefore carries an explicit `<exclude>` for that pair; this test fails if it is
removed, or if any other pair of arm bodies collides.

## Setup

- Two scenes, both built on kinova_sim's `gen3.xml`:
  - `wipe_scene.xml`;
  - a plug scene with the `peg` fixture (`test/insertion_fixtures.py`), socket out of reach.
- "The arm" is `base_link` and every body below it: the seven links, the sensor housing and
  the tool, plug included.

## How, in plain words

1. Seed the tool-down pose and settle (2000 steps; settling fails if the arm still moves).
2. List every active contact whose two geoms both belong to the arm.
3. The list must be empty.

## If it fails

The message lists each pair and its penetration.
- `base_link <-> shoulder_link` at about 12 mm: the `<exclude>` in `gen3.xml` is missing or
  names the wrong bodies.
- Any other pair: a new geom in the tool or the plug collides with the arm, or the pose
  changed. Add an exclude only after checking that the overlap is a mesh artefact and not a
  real collision.
