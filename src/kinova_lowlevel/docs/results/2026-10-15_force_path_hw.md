# Force path in the 1 kHz loop — first hardware runs (15 Oct 2026)

**Erratum:** the sensor x/y mapping used in these runs was later corrected to Rz(-90 deg).
fz, and every f_n result here, is unaffected.

**Result.** Measured force from an external 6-axis F/T sensor now reaches the
1 kHz low-level control loop of a Kinova Gen3 on real hardware. A fresh sample
arrives on 94–96 % of cycles, is never stale for two cycles in a row, and is at
most 1.7 ms old when the loop reads it. Adding the ROS thread that delivers it
left the loop's timing inside the range measured without it.

**Scope.** In this build the force is **logged only**. The control chain still
receives 0 N; sign convention, tare and frame projection are wired in by a later
step. These runs therefore test *delivery* and *timing*, not force control.

---

## 1. System under test

```mermaid
flowchart TB
    S["MAE SensuReal F/T sensor<br/>6-axis, sampling 1 kHz"]
    P["mae_sensor_node.py<br/>Python lifecycle node<br/>sensor → tool frame: Rz(+90°)<br/>stamps at packet receive"]
    D(["/wrench_raw<br/>geometry_msgs/WrenchStamped<br/>RELIABLE, depth 5"])

    subgraph PROC["step1_loop process"]
        direction TB
        H["ROS helper thread<br/>ForceSubscriber<br/>normal priority, any CPU<br/>stamps t_rx (steady_clock)"]
        M[["ForceMailbox<br/>lock-free seqlock<br/>1 writer / 1 reader<br/>newest sample wins"]]
        L["1 kHz loop thread<br/>SCHED_FIFO 80, CPU 2<br/>absolute-time pacing"]
        K["Kortex SDK threads<br/>inherit FIFO 80, CPU 2"]
        C[("step1_loop.csv<br/>written after the run")]
    end

    A["Kinova Gen3 7-DoF<br/>low-level servoing<br/>joint position commands"]

    S -- "UDP, 1 kHz" --> P
    P -- "publish ~1000 Hz" --> D
    D -- "DDS" --> H
    H -- "write(fx, fy, fz, t_rx)" --> M
    M -- "read(), never blocks<br/>age p50 0.5 ms, p99.9 1.1 ms" --> L
    L <-- "Refresh(): UDP round trip<br/>p50 0.27–0.31 ms, p99.9 0.81–0.83 ms" --> A
    K -. "SDK transport" .- L
    L -. "per-cycle record" .-> C
```

*Figure 1. Data flow. Solid arrows carry data every cycle; dotted arrows are
infrastructure. Latency labels are measured values from Section 3. The loop
thread is the only one on the control path that must meet a 1 ms deadline; the
ROS helper hands its sample over through a lock-free mailbox so it can never
make the loop wait.*

**One loop cycle (1 ms budget):**

| Stage | What happens |
|---|---|
| 1. `Refresh()` | Send last cycle's joint command, receive joint feedback (UDP to the arm). |
| 2. Observation | Joint positions: wrapped [0, 360) → signed (−180, 180] → radians. |
| 3. Action | Scripted or zero action, held across the policy period (77 cycles). |
| 4a. Force | `ForceMailbox::read()` — newest sample and its age. Logged only. |
| 4b. Control chain | DLS IK, safety filter, integration (force input = 0 N in this build). |
| 5–7. Guards | HOLD counter (consecutive IK failures), GAP abort (commanded vs measured). |
| 8. Stage command | Wrap to [0, 360), advance frame and command ids; sent at the next `Refresh()`. |
| 9. Sleep | `sleep_until` the next absolute 1 ms boundary. |

**Why the threads are arranged this way.** On Linux a new thread inherits the
priority and CPU affinity of the thread that creates it. `step1_loop` starts the
ROS subscriber *before* raising itself to real-time, so the ROS and DDS threads
stay at normal priority and cannot preempt the loop. Threads created *after* the
raise inherit SCHED_FIFO 80 on CPU 2; the captured thread list shows four such
threads besides the loop. They belong to the Kortex SDK: the same binary built
against the mock SDK, which creates no transport threads, runs with exactly one
real-time thread and 15 threads in total instead of 19. This matches the
configuration of every earlier hardware timing run, which ran the whole process
under `chrt -f 80 taskset -c 2`.

---

## 2. Setup

| Item | Value |
|---|---|
| Arm | Kinova Gen3 7-DoF, firmware bundle 2.6.0-r.6, low-level servoing (position) |
| Sensor | MAE SensuReal FTSE-70-130-E-1-E, UDP, 1 kHz, tared at node activation; nothing mounted on its tool side |
| Host | Ubuntu 24.04, ROS 2 Jazzy, loop thread SCHED_FIFO 80 pinned to CPU 2 |
| Build | `-DUSE_KORTEX_MOCK=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo` |
| Run length | 60 000 cycles (60 s) each |

| Run | Action source | Operator | Purpose |
|---|---|---|---|
| **A1** | Zero (arm holds pose) | Hands off | Timing with the ROS thread present; sensor at rest |
| **A2** | Zero (arm holds pose) | Hand presses on the sensor | Force reaches the loop under load |
| **B** | Scripted motion: vx, vy ±2 cm/s; wx ±0.05 rad/s; wz ±0.1 rad/s | Hands off | Timing under motion; force with nothing touching the sensor |

The **baseline** is the 5 Oct 2026 hardware runs of the same loop *without* the
force path (no ROS thread), zero action, four poses.

---

## 3. Results

| Metric | Baseline 5 Oct (no ROS) | A1 | A2 | B |
|---|---|---|---|---|
| Cycles / aborts | 60 000 / 0 | 60 000 / 0 | 60 000 / 0 | 60 000 / 0 |
| HOLD cycles / safety-refused cycles | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Missed deadlines | 3–14 | 3 | 15 | 13 |
| `Refresh()` round trip p50 / p99.9 [µs] | 310–332 / 822–854 | 314 / 810 | 270 / 826 | 278 / 812 |
| `Refresh()` slower than 700 µs [cycles] | 849–1082 | 452 | 583 | 737 |
| Own compute p50 / p99.9 [µs] | ~13 / 111–129 | 11 / 182 | 10 / 70 | 11 / 69 |
| Cycle period p50 / p99.9 [µs] | — | 1000 / 1207 | 1000 / 1220 | 1000 / 1210 |
| Max commanded-vs-measured gap [deg] | 0.001–0.011 | 0.003 | 0.007 | 0.210 |
| Force samples received | — | 60 432 | 60 822 | 60 921 |
| Cycles with a new force sample | — | 95.5 % | 96.1 % | 93.9 % |
| Longest run of stale cycles | — | 1 | 1 | 1 |
| Force age p50 / p99.9 / max [µs] | — | 492 / 1147 / 1382 | 497 / 1124 / 1406 | 531 / 1123 / 1716 |
| Force noise at rest, std x / y / z [N] | — | 0.07 / 0.09 / 0.08 | — | — |
| Real-time threads (FIFO 80, CPU 2) | — | 5 of 19 | 5 of 19 | 5 of 19 |

### How to read this table

- **Missed deadline** — a cycle whose work finished after its absolute 1 ms
  deadline. The loop then skips to the next free slot instead of bunching up
  late cycles. The arm's firmware tolerated every miss (no fault in any run).
- **`Refresh()` round trip** — time spent inside the single Kortex call that
  sends the command and returns joint feedback. This is the network path to the
  arm and dominates the cycle.
- **Own compute** — everything the loop does besides `Refresh()`: IK, safety
  filter, force read, guards, command staging. Computed per cycle as
  end-to-end time minus round trip. The median is ~1 % of the budget; the p99.9
  is operating-system preemption, not arithmetic.
- **Cycle period** — time from one cycle start to the next. A p50 of exactly
  1000 µs shows the absolute-time pacing holds the rate.
- **Gap** — largest difference between commanded and measured joint angle in
  the run. Small under a held pose (gravity sag), larger under motion because
  the arm's servo lags its target. The abort threshold is 1.5°.
- **New force sample** — the fraction of cycles in which the mailbox held a
  sample the loop had not yet seen. The rest reused the previous sample.
- **Longest run of stale cycles = 1** — the loop never went two cycles in a row
  without fresh force.
- **Force age** — time from the helper thread receiving a sample to the loop
  reading it. It does **not** include the sensor → Python → DDS hop (see
  Limitations).

### Hand presses in run A2

Events with |F| > 2 N lasting at least 0.2 s, force in the tool frame:

| # | Start [s] | Duration [s] | Mean fx / fy / fz [N] | Peak fx / fy / fz [N] |
|---|---|---|---|---|
| 1 | 13.9 | 2.2 | +0.0 / −0.1 / −9.1 | −0.2 / −0.4 / −12.4 |
| 2 | 18.1 | 1.0 | +2.6 / −0.3 / −0.2 | +3.2 / −0.6 / +0.2 |
| 3 | 20.5 | 2.1 | −6.2 / +0.3 / +0.0 | −8.0 / +0.4 / +0.5 |
| 4 | 24.4 | 2.0 | +6.4 / −1.7 / +6.9 | +8.3 / −2.5 / +8.7 |
| 5 | 28.1 | 1.7 | +3.5 / +1.0 / −5.6 | +11.6 / −2.7 / −2.7 |
| 6 | 32.9 | 1.0 | −6.2 / +1.2 / −0.1 | −8.4 / +1.2 / +0.0 |
| 7 | 39.2 | 0.7 | −0.1 / −7.0 / −0.9 | −0.3 / −10.6 / −1.5 |

Single-axis presses (#1 z, #3 and #6 x, #7 y) appear on one channel with the
other two near zero, so the three axes are not mixed on the way into the loop.
Neither the presses nor their timing changed the loop's timing.

---

## 4. Findings

1. **The force path works at 1 kHz on hardware.** Delivery is 94–96 % fresh per
   cycle with at most one stale cycle in a row, and the sample is at most 1.7 ms
   old at read time. The stale cycles are consistent with two independent ~1 kHz
   clocks (sensor and loop) drifting against each other; the mailbox simply
   returns the newest sample.
2. **Adding the ROS thread did not degrade the loop.** Round-trip percentiles,
   own compute and missed deadlines all stay within the no-ROS baseline. Misses
   cluster in short bursts of slow `Refresh()` calls, the same pattern seen
   before the force path existed.
3. **A sign error in the sensor-to-tool rotation was found and fixed during
   bring-up.** The driver had applied Rz(−90°) instead of Rz(+90°), flipping the
   sign of fx, fy, tx and ty while leaving fz unchanged. It was invisible in the
   earlier wiping demo, which used only fz. Corrected and verified by hand
   presses along tool +x, +y and −z on `/wrench_raw` before these runs.
4. **The loop's own work is ~1 % of the budget.** The 1 ms deadline is set by
   the round trip to the arm, not by the control math.
5. **The tared sensor drifts measurably within one minute.** With nothing
   mounted on the sensor and nothing touching it, a straight-line fit over the
   60 s of run B gives a drift of 0.07 / 0.18 / 0.05 N/min on x / y / z. A
   single tare at start-up therefore goes stale on the timescale of a task,
   so when to re-tare is an input to the force-controller design.

---

## 5. Limitations

- **Log-only.** The measured force is not yet used by the controller. Nothing
  here shows force-control performance.
- **Partial latency.** Force age starts when the C++ helper receives the
  message. The sensor → Python → DDS segment is not measured here.
- **Sign check location.** The sign convention was verified by hand presses on
  the ROS topic. The loop copies the values unchanged, but no press with a
  recorded protocol was logged inside the loop.
- **No payload.** Nothing was mounted on the sensor. The gravity load of a
  mounted fixture or gripper, and how it changes with orientation, is not
  characterised here.
- **Drift, one run.** The drift figure comes from a single 60 s run with the
  arm moving; it is not a long-term or temperature-controlled measurement.
- **One arm, one host, one pose per run type.** Three 60 s runs; no long-duration
  or thermal test.
- **CSV detail.** At the start pose of run B, joint 3 sits at exactly 180°, the
  seam of the signed convention, so its logged angle flips between ±180°. The
  gap check compares on the circle and is unaffected; offline analysis must
  unwrap that column.

---

## 6. Reproduce

```bash
# Hardware build (separate tree from the mock build)
colcon build --packages-up-to kinova_lowlevel \
  --build-base build_hw --install-base install_hw \
  --cmake-args -DUSE_KORTEX_MOCK=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo

# Terminal 1: sensor driver
ros2 run mae_sensor_driver mae_sensor_node
ros2 lifecycle set /mae_sensor_node configure
ros2 lifecycle set /mae_sensor_node activate

# Terminal 2: the loop (no sudo, no chrt; needs rtprio >= 80 for the user)
install_hw/kinova_lowlevel/lib/kinova_lowlevel/step1_loop | tee run.log

# During the run: thread placement
ps -L -o tid,cls,rtprio,psr,comm -p $(pgrep -x step1_loop) > threads.txt

# Afterwards: every number in Section 3
python3 tools/analyze_force_path_run.py <runA1_dir> <runA2_dir> <runB_dir>
```

The per-cycle CSVs (~17 MB per run) are not published. The run summaries
(`run.log`) and thread captures (`threads.txt`) are in
[`2026-10-15_force_path_hw/`](2026-10-15_force_path_hw/), and
`tools/analyze_force_path_run.py` regenerates every table in this document from
the CSVs.
