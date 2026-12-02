# test_phase_detector

## Goal

Prove that `PhaseDetector` changes phase on exactly the cycle its debounce count
completes, ignores short glitches, does not chatter at the INSERT line, and fires
the task-frame freeze trigger once per touch.

## Setup

One plug: lead 3 mm, seat 19 mm. Every other parameter is at its default: insert
margin 2.0 mm, hysteresis 0.5 mm, seat tolerance 1.0 mm; 5 cycles to enter
CONTACT, 50 to leave it, 10 to enter or leave INSERT, 200 to seat. So INSERT is
entered at depth ≥ 5.0 mm, left below 4.5 mm, and SEATED needs depth ≥ 18.0 mm.
The cycle index k starts at 0, with one `update()` per k. A condition that starts
holding at cycle k0 completes an N-cycle count at k0 + N − 1.

## How, in plain words

1. **Sequence: exact transition cycles.**
   - The inputs are: free space for k 0–9; touching the face for k 10–29; 5.5 mm
     deep for k 30–59; 18.5 mm deep for k 60–300.
   - The phase must be APPROACH up to k 13, CONTACT from k 14, INSERT from k 39 and
     SEATED from k 259, at every cycle.
   - This proves each debounce counts exactly 5, 10 and 200 consecutive cycles,
     with no off-by-one.
2. **Debounce: a spike is rejected.**
   - Contact is on for 4 cycles (k 0–3), then off for 20; the phase stays
     APPROACH throughout.
   - Contact then comes back from k 24. The phase is still APPROACH at k 27 and
     becomes CONTACT at k 28, the 5th cycle.
   - This proves a broken count restarts from zero, and that the threshold is
     exactly 5.
3. **Hysteresis.**
   - INSERT is entered as in test 1 (k 39).
   - For 100 cycles the depth is 4.6 mm, between the exit line (4.5 mm) and the
     entry line (5.0 mm); the phase must stay INSERT.
   - At 4.4 mm the phase returns to CONTACT on the 10th cycle (k 149).
   - On that cycle `contactEnteredThisCycle()` must be false: this is not a new
     touch, so the task frame must not be frozen again mid-insertion.
4. **Freeze trigger fires once.**
   - With test 1's inputs, `contactEnteredThisCycle()` is true at k 14 only, and
     false at every other k from 0 to 300.
   - This proves the trigger lasts exactly one cycle, so the task frame is frozen
     once, on the touch.

## If it fails

- **Test 1**, a transition one cycle early or late: a count compares with `>` instead
  of `>=`, starts at 1 instead of 0, or does not reset on a phase change. A
  transition at the wrong depth means a line (margin, tolerance) is computed wrongly.
- **Test 2**, CONTACT entered during the spike or before k 28: a counter is not reset
  when its condition breaks, so short glitches add up.
- **Test 3**, INSERT left during the 4.6 mm stretch: the exit line ignores the
  hysteresis, and the one-hot would chatter at the entry line. The trigger true at
  k 149: the freeze fires on INSERT → CONTACT and would re-freeze the task frame
  mid-insertion.
- **Test 4**, the trigger true on more than one cycle: it is not cleared at the start of
  each `update()`, or it fires on a phase other than APPROACH → CONTACT.
