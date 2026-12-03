# Force hold and wipe in the 1 kHz loop — hardware runs

**Result.** With the admittance reflex closing the loop on the measured normal force, the
Kinova Gen3 held a 5 N press on a rigid surface at **4.999 ± 0.128 N** and wiped along it at
**4.976 ± 0.443 N**, in contact on 100 % of the wipe's cycles. On a sponge the same press was
still rising when the 60 s run ended. No run had a HOLD cycle, an abort, a safety-filter
intervention or an overload, and the loop kept its 1 kHz timing.

---

## 1. Setup

| Item | Value |
|---|---|
| Recorded | 19 Oct 2026 |
| Arm | Kinova Gen3 7-DoF, low-level servoing, joint position commands |
| Sensor | MAE FTSE-70-150-E-2, UDP, 1 kHz, between the flange and the tool |
| Tool | Wipe test handle. Mount: flange → MAE sensor → handle, 113 mm flange to tool end (sensor 28 mm + handle 85 mm). Contact on the side of the grip bar |
| Task frame | task x = base x, task y = base −y, task z = base −z (press straight down), as each run printed it |
| Start | The arm's pose at launch, tool pointing down (tool z within 0.72° of base −z on every contact cycle checked); start height above the surface set by hand, not measured |
| Loop | 1 kHz, policy period 77 cycles (12.987 Hz action hold) |
| DLS damping λ | 0.05 |
| Reflex | P only: kp 0.0003 m/s per N, ki 0, \|vz\| ≤ 0.02 m/s; approach 2 mm/s until contact |
| Contact switch | on at 1.0 N, off below 0.5 N |
| Overload | unload if f_n > 20 N |
| Force path | f_n = force on the tool along the task normal. Sensor tared in free space by the sensor node; in hold and wipe `step1_loop` refuses to start if \|mean f_n\| > 0.5 N in free space. Start checks read −0.171 N (`hw_hold`), −0.419 N (`hw_hold_rigid`), +0.042 N (`hw_wipe_rigid`) |

**Source of the settings.** λ, the reflex gains, the approach speed, the contact switch, the
start check and the overload limit are
read from a source snapshot of `ControlCycle` and `step1_loop` taken 40 min before the first
run. The run summaries independently confirm the 1 kHz loop and the 77-cycle policy period.

| Run | Surface | Mode | Command |
|---|---|---|---|
| `hw_free` | none | free | scripted motion in free space, f_des = 0 |
| `hw_hold` | sponge (compliant) | hold | f_des = 5 N for the whole run |
| `hw_hold_rigid` | rigid | hold | f_des = 5 N for the whole run |
| `hw_wipe_rigid` | rigid | wipe | f_des = 5 N; after contact a wipe along task x, \|vx\| ≤ 5 mm/s; then unload (f_des = 0) |

Each run is 60 000 cycles (60 s).

---

## 2. Force results

| Run | Window | f_n mean ± std [N] | f_n min / max [N] | In contact |
|---|---|---|---|---|
| `hw_hold_rigid` | first cycle with f_n ≥ 4.9 N → end of run: cycles 20978–59999, 39.0 s | **4.999 ± 0.128** | 4.384 / 5.403 | 100 % |
| `hw_wipe_rigid` | tangential-motion window: cycles 12012–49510, 37.5 s | **4.976 ± 0.443** | 3.713 / 6.583 | 100 % |
| `hw_hold` (sponge) | did not settle within the 60 s run; last 10 s, cycles 50000–59999 | 4.76 ± 0.12, still rising | 4.227 / 5.181 | 100 % |

**Windows.** The rigid hold is measured from the first cycle at which f_n reaches 4.9 N, so
the approach and the first rise are excluded. The wipe is measured over the cycles in which a
tangential velocity is commanded, the stroke itself. The sponge never reached a steady force: its
1 s means over the last 10 s run from 4.66 to 4.86 N, a linear slope of +0.020 N/s. The slow,
unsettled rise is expected on a sponge, whose response under a P-only reflex is far slower than
on a rigid surface; this run shows contact held on a compliant surface, not a settled force.

**Force mapping.** The sensor's x/y mapping used in these runs was later corrected to
Rz(−90°). f_n is the force along the task normal, which was within 0.72° of the tool z axis on
every contact cycle checked, and the correction changes only the tool x/y components (at most
1.62 N in these runs). Its effect on f_n is therefore below 2 · sin(0.72°) · 1.62 N ≈ 0.04 N,
small against the spreads above; the z-axis results stand.

---

## 3. Loop timing and guards

| Metric | `hw_free` | `hw_hold` | `hw_hold_rigid` | `hw_wipe_rigid` |
|---|---|---|---|---|
| Missed deadlines (of 60 000) | 11 | 0 | 0 | 2 |
| `Refresh()` round trip p50 / p99.9 [µs] | 295 / 832 | 281 / 751 | 300 / 771 | 297 / 767 |
| Own compute p50 / p99.9 [µs] | 11.0 / 69.7 | 6.7 / 46.4 | 9.2 / 79.4 | 10.1 / 86.2 |
| Cycle period p50 / p99.9 [µs] | 1000 / 1221 | 1000 / 1081 | 1000 / 1148 | 1000 / 1140 |
| Force age p99.9 [µs] | 1112 | 1102 | 1143 | 1169 |
| Max commanded-vs-measured gap [deg] | 0.146 | 0.031 | 0.031 | 0.029 |
| HOLD cycles / aborts | 0 / no | 0 / no | 0 / no | 0 / no |
| Safety-filter interventions | 0 | 0 | 0 | 0 |
| Overload unload | no | no | no | no |

`Refresh()` round trip is the time inside the one Kortex call that sends the command and
returns joint feedback; own compute is everything else the loop does in a cycle. Missed
deadlines are replayed from the logged cycle times and match the counts each run printed.
Interventions and the overload flag come from the run summaries; every other number from the
per-cycle logs.

---

## 4. Sign check

A separate free-space run with three hand presses on the tool, measured from the run's median
force (the sensor was not zeroed for it):

| # | Start [s] | Duration [s] | Peak change fx / fy / fz [N] |
|---|---|---|---|
| 1 | 19.7 | 3.3 | +6.1 / −0.7 / +0.3 |
| 2 | 27.7 | 4.7 | +1.2 / +6.7 / +1.6 |
| 3 | 35.4 | 3.8 | +0.4 / +0.7 / **−15.5** |

The only claim from this run is the z sign: **pressing on the tool reads negative Fz** in the tool
frame, which is the sign the force path assumes. The run used the earlier Rz(+90°) sensor
mapping and the x/y press directions were not recorded, so presses 1 and 2 verify nothing about
the x/y axes.

---

## 5. Limitations

- **λ = 0.05 at the time.** The production value is now λ = 0.01; these runs have not been
  repeated at 0.01.
- **No rise-time claim.** The start height above the surface was set by hand, so the time from
  the start to contact and to 5 N is not a property of the controller.
- **The sponge run did not settle**, so it gives no steady-state accuracy on a compliant surface.
- **One arm, one tool, one pose, one run per condition.** No repeat runs, no long-duration test.
- **Policy period 77 cycles** in these runs; the current loop uses 33.

---

## 6. Reproduce

```bash
# Every number in sections 2-4, from each run's per-cycle step1_loop.csv
python3 tools/analyze_hold_wipe_run.py <hw_free> <hw_hold> <hw_hold_rigid> <hw_wipe_rigid>
python3 tools/analyze_hold_wipe_run.py --presses <sign_check>
```

The tilt line needs the `kinova_py` binding (workspace sourced); everything else needs only
numpy. The per-cycle CSVs (~19 MB per run) are not published. Each run's summary as printed by
`step1_loop` (`summary.txt`) and the script's output (`analysis.txt`) are in
[`2026-10-19/`](2026-10-19/); the sign check's press table is in
[`2026-10-16_sign_check/summary.txt`](2026-10-16_sign_check/summary.txt).
