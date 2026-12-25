---
venue: IROS
year: 2025
repo: Robotics-STAR-Lab__LA-Planner
url: https://github.com/Robotics-STAR-Lab/LA-Planner
commit: fe85a78
paper: Perception-aware Planning for Quadrotor Flight in Unknown and Feature-limited Environments
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_trials.py, docker/headless.launch, docker/slow_clock.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "bundled: the authors' scene and feature clouds of the three maps"
demo: "flies the authors' three scenes headless with the released launch files, reads the planner's own verdict and planning times, and compares success rate, navigation time and runtime with Table I"
run_command: "docker build -t laplanner:demo . && docker run --rm laplanner:demo"
result: partial
result_detail: "Table I, scenes a and b: 20/20 each with the released build (paper 100/100), 48.9 and 16.8 s (paper 42.4 and 15.8); scene c (paper 92/100, 111 s): 10/17 as released and 16/23 with the main node optimised, both in real time on a busy host (criterion 24/30: FAIL), 14/15 and 135 s with the clock at half speed (diagnosis); baselines and ablation not in the repository"
fixes: "libdw-dev missing from the README; main node forced to a Debug build by its CMakeLists.txt, optimised by a build flag; headless launch file; optional slower clock for a busy computer; rviz_plugins left out"
image_size: 4.4 GB
build_minutes: 7
work_minutes: 279
date: "2026-12-24"
---

## Summary
LA-Planner builds and flies headless on Noetic without a GPU. In the first two scenes of Table I it reached the goal in **every one of
the 100 counted flights** (50 per scene; paper: 100/100 each). With the released parameters the navigation times are 6 to 15 % above the paper's.
In the third scene, the long corridor (paper: 92/100), fewer flights succeed, and the computer seems to matter:

- as released, in real time on our busy computer: **10 of 17**;
- with the main node compiled with optimisation, still in real time: **16 of 23**;
- the same build with all nodes on a clock at half speed, so that the load matters less: **14 of 15**.

The third rate agrees with the paper. The pass criterion, written before the first run, fails in both counted sets, so the
result is `partial`. The third set is a diagnosis made afterwards and does not replace them.

## Repository
Planner packages (`perception_aware_planner`) and a quadrotor simulator (`uav_simulator`), one launch file per scene. Read before running:

- **No visual-inertial odometry in the simulation.** The pose is the simulator's. "Localization" fails when 8 or fewer mapped
  features are visible, or 6 or fewer shared with recent frames, for longer than t_f (`failure_detector.cpp:120-126`). The paper judges the
  simulation the same way (Fig. 6). It gives a localization error only for its real flights, so there is none to compare here.
- **Success** is the planner's own verdict (`Task Success!!!`, or `Task failed!!!` with NOVIEWPOINT, LOCALIZATION or COLLISION).
- **Depth rendering** runs on the CPU: `local_sensing/CMakeLists.txt:7` sets `ENABLE_CUDA false`. We used that. The paper does not say
  which version it used.
- **Two parameters differ from the paper**: a_max is 2.25 m/s² (`exploration.launch:85`; paper 1.5) and t_f is 0.45 s
  (`algorithm.xml:75`; paper 0.35).
- **Not in the repository**: the baselines (Zhang's method, APACE-R, APACE-E), a switch or scene for the ablation of Fig. 7, and
  the online feature map of the real flights (issue #3).
- Issue #2 ("the project lags after running for a while") describes what we saw in the third scene.

## Steps
1. **Criterion**, before the build (`criterion.txt`): 20/20/30 flights in map1/map2/map3 (paper: 100 each, which would take about 6 hours).
   In every map: success at least 18/20, 18/20 and 24/30; mean navigation time within 25 % of the paper; mean over flights of the
   longest planning time at most twice the paper's "algorithm runtime". Every launch counts.
2. **Image.** The first build stopped with `cannot find -ldw`: `traj_server` needs `libdw-dev`, which the README does not list. `rviz_plugins` is
   left out.
3. **Smoke run**, one flight per map: map1 and map2 succeeded; map3 never took off (see Findings, 3).
   Eight further launches of map3 all took off. We kept the criterion and counted such launches as failures.
4. **Set 1, released build.** Stopped after 17 flights in map3: with 7 failures, 24 of 30 was out of reach.
5. **Suspected cause** (measured later, see "Checks for the pull request"). `exploration_manager/CMakeLists.txt:7` sets the build type to `Debug`, whatever the command line says, so the main node is
   compiled without optimisation. In map3 its single thread falls behind the 200 Hz odometry: a replan that should start within one timer
   period (0.05 s) waited 0.04 to 0.25 s in the median of a flight, and once 28 s. In map1 and map2 the median was always about 0.05 s.
6. **Set 2, optimised build**, same sources and criterion. Only the flags of that package change
   (`-DCMAKE_CXX_FLAGS_DEBUG="-g -O3"`). Stopped by the same rule after 23 flights in map3.
7. **Set 3, diagnosis**: map3, build of set 2, all nodes on a `/clock` at half speed (`docker/slow_clock.py`), 15 flights planned and flown.
   A first attempt was stopped during its first flight, because the simulator then sent odometry at 1000 Hz instead of 200 Hz; the clock now starts near zero.
8. **Set 4, the paper's a_max and t_f**: map1 and map2 only, 10 flights each. Ten flights in map3 had been planned as well and were dropped for time.

## Result
Success, navigation time (mean of the successful flights) and algorithm runtime (longest planning time of a flight; mean and median over flights):

| Scene | Set | Success | Navigation time (s) | Runtime, mean / median (ms) |
| --- | --- | --- | --- | --- |
| (a) map1 | **Paper, Table I** | **100/100** | **42.41** | **45.21** |
| | 1, released build | 20/20 | 48.94 | 87.1 / 55.5 |
| | 2, optimised | 20/20 | 48.64 | 90.9 / 56.5 |
| | 4, optimised, paper's a_max and t_f | 10/10 | 51.92 | 62.3 / 62.0 |
| (b) map2 | **Paper, Table I** | **100/100** | **15.76** | **23.12** |
| | 1, released build | 20/20 | 16.76 | 38.2 / 37.0 |
| | 2, optimised | 20/20 | 16.81 | 29.2 / 27.5 |
| | 4, optimised, paper's a_max and t_f | 10/10 | 18.35 | 44.0 / 43.0 |
| (c) map3 | **Paper, Table I** | **92/100** | **110.95** | **62.33** |
| | 1, released build | 10/17 | 144.04 | 119.1 / 74.0 |
| | 2, optimised | 16/23 | 125.47 | 396.1 / 74.0 |
| | 3, optimised, half speed | 14/15 | 134.68 | 547.6 / 144.0 |

**Against the criterion:**

- Set 1 fails in map3, in success and in navigation time (+30 %, limit 25 %).
- Set 2 fails in map3 (success and runtime) and in map1 by 0.5 ms of runtime (90.9 against a limit of 90.4).
- Set 3 meets success and navigation time (+21 %) but not runtime.
- Set 4 meets all three limits in its two maps. The lower a_max makes the flights slower, so it does not explain why ours take longer than the paper's.

**Failures in map3:**

| Set | No viewpoint | Localization | Collision | Odometry gap | Crash | Never took off |
| --- | --- | --- | --- | --- | --- | --- |
| 1 (7 of 17) | 0 | 2 | 1 | 2 | 2 | 0 |
| 2 (7 of 23) | 4 | 0 | 1 | 1 | 0 | 1 |
| 3 (1 of 15) | 1 | 0 | 0 | 0 | 0 | 0 |

- *Odometry gap* comes from the host: the planner aborts itself when two poses are more than 25 ms apart (`failure_detector.cpp:81-84`).
- *Crash* and *never took off* happened in slow starts (Findings, 2 and 3).
- *No viewpoint* also occurred at low load and without lag (set 2, flight 7; set 3, flight 5), so it belongs to the method. The paper's 8 % and the README's note on map3
  allow for such failures.

**Runtime.** The typical flight is close to the paper: medians of 56, 28 and 74 ms (set 2) against 45, 23 and 62 ms. The means are high because of rare
kinodynamic A* searches of 0.3 to 3.8 s. The paper reports no spread, and does not name the computer of its simulations.

**Our own measurements**, not in the paper (set 2, successful flights): mean path length 43.9, 16.1 and 102.5 m; mean number of visible features
43.7, 38.4 and 48.2; smallest distance from the vehicle's centre to a point of the scene 0.41, 0.85 and 0.27 m; final distance to the goal at most 0.15 m.
The simulated vehicle kept 94 to 100 % of real time in set 2.

Output of set 1 for map1:

```
[demo] map1: success 20/20 (paper 100/100, need 18) ok | navigation time 48.94 s (paper 42.41) ok | algorithm runtime 87.10 ms (paper 45.21) ok
```

Default command with the image of the replication branch, one flight per scene, run once. It ends with FAIL because this flight in map3 found no viewpoint
(the demo of the pull request prints the same criteria but ends differently, see "Checks for the pull request"):

```
[demo] map1: success 1/1 (paper 100/100, need 1) ok | navigation time 43.66 s (paper 42.41) ok | algorithm runtime 56.00 ms (paper 45.21) ok
[demo] map2: success 1/1 (paper 100/100, need 1) ok | navigation time 16.80 s (paper 15.76) ok | algorithm runtime 25.00 ms (paper 23.12) ok
[demo] map3: success 0/1 (paper 92/100, need 1) NO | navigation time nan s (paper 110.95) NO | algorithm runtime 62.00 ms (paper 62.33) ok
[demo] RESULT: FAIL
```

## Findings for the authors
1. `exploration_manager/CMakeLists.txt:7` (`set(CMAKE_BUILD_TYPE Debug)`) overrides the `Release` of line 4 and of the README command. In alternated flights
   the main node then uses about 15 % more CPU time; the success rate did not change (see below).
2. Null pointer: when no viewpoint of the first planning gives a trajectory, the state machine goes START_IN_STATIC, RETRY, REPLAN and `setStopTimeReplan()`
   reads `last_traj_`, which does not exist yet (`perception_aware_exploration_fsm.cpp:537`). Seen as a segmentation fault in 2 of 17 flights of set 1; the stack
   traces in their logs name this function. One line at the start of `informReplan()` avoids it: `if (last_traj_ == nullptr) return;` (tested, see below).
3. A launch can stay in INIT ("No Frontier") for ever. In the smoke run the scene cloud arrived 0.65 s after the planner started. A frontier found
   without a usable viewpoint is set aside (`frontier_finder.cpp:639`) and looked at again only when its cells change, which does not happen while the
   vehicle hovers. Is that the cause? It fits, but we did not confirm it.
4. `perception_aware_exploration_fsm.cpp:414` compares a time since the start of the trajectory with an absolute time, and lines 419-421 then
   overwrite the values set in that branch. An `else` seems to be missing. We saw no effect of it (see below).
5. `libdw-dev` is missing from the README's dependencies.

## Checks for the pull request (2026-12-24)
Extra flights on a scratch copy of the sources, one at a time, with the released launch files. They do not change the results above.

- **Build type, same sources, flights alternated** (3 + 3 in map1, 3 + 3 in map2, 4 + 4 in map3). As released / optimised with `-O3`, means:

  | Scene | CPU time of the main node per second | Planning time, mean of all plans (ms) | Longest replan wait of a flight (s) | Host load | Success |
  | --- | --- | --- | --- | --- | --- |
  | map1 | 1.26 / 1.07 | 20.2 / 15.1 | 0.07 / 0.06 | 20.6 / 18.9 | 3 of 3 / 3 of 3 |
  | map2 | 1.24 / 1.08 | 17.8 / 12.6 | 0.06 / 0.06 | 11.8 / 9.7 | 3 of 3 / 3 of 3 |
  | map3 | 1.52 / 1.31 | 26.3 / 18.1 | 0.48 / 0.14 | 10.9 / 18.0 | 4 of 4 / 3 of 4 |

  The released build always used more CPU time (about 15 %), and its longest waits in map3 were longer (0.16 to 0.91 s against 0.09 to 0.26 s) although the host was
  less busy then. The median wait was 0.02 to 0.05 s in all map3 flights, so the much longer waits of set 1 did not come back. The success rate was not better with optimisation (the failed flight was LOCALIZATION).
  So the build type can explain a part of the delays of set 1, but we have no sign that it causes the failures.
- **Null pointer**, with a first planning that is made to fail (`PATH_SEARCH_FAIL`, as in the two crashed flights): without the added line the node crashed in 3 of 3 launches,
  with it 4 of 4 flights (two in map1, two in map2) reached the goal.
- **Lines 414-421** corrected (duration instead of absolute time, `else` added): 3 flights in map1 and 3 in map2, all successful, 47.3 and 15.0 s against 44.2 and 16.8 s without the
  correction, within the usual spread. `evaluateDeBoorT` limits the time to the end of the position trajectory, which may be why it does not matter.
- **Demo.** With one flight in map3 the default demo ended with FAIL in our run, and the paper itself has failures there. The demo now prints each criterion with the same limits, and its exit code
  only tells whether the working parts work: map1 and map2 reach the goal, and map3 flies until the planner gives its verdict. `STRICT=1` asks for every criterion.
  Run once completely with the image of the pull request (host load 12 to 20): 9 of 9 criteria met, 45.1, 18.2 and 108.5 s, exit code 0. This is one flight per scene, so it does not change the result.
  Run once at half speed (`SPEED=0.5`, load about 12 to 16): 9 of 9 as well, map3 in 121.9 s. The exit codes were also tested with made-up outcomes.
- **Parameters.** Read again in the page image of the paper: v_max 1.5 m/s, a_max 1.5 m/s², t_f 0.35 s (Sec. VI-A).

## How to reproduce
```
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/Robotics-STAR-Lab__LA-Planner.git
cd Robotics-STAR-Lab__LA-Planner
docker build -t laplanner:demo .
# one flight per scene, about 5 minutes, about 3 free CPU cores; map3 can fail, see above
docker run --rm laplanner:demo
# set 2 (<out> must be writable by uid 1000)
docker run --rm -e TRIALS="20 20 30" -e START_RETRIES=0 -e LA_OUT=/out -v <out>:/out laplanner:demo
# set 3: add -e SPEED=0.5 and TRIALS="0 0 15"; set 4: add -e PAPER_PARAMS=1 and TRIALS="10 10 0"
# set 1, the build of the repository as it is:
docker build --build-arg NODE_FLAGS=-g -t laplanner:asreleased .
```

## Limitations / notes
- The computer (Intel i7-11700KF, 16 threads) was shared: its load was between 4 and 34 during the flights. Containers had 3 CPUs; the build used 3 jobs. No GPU was used.
- Set 1 and set 2 were not flown at the same load, so their difference in map3 is not a clean measure of the compiler flags.
- At half speed the frontier thread, which sleeps in wall time, runs twice as often per second of flight. Set 3 is therefore not identical to an idle computer.
- Sets 1 and 2 were stopped at the seventh failure in map3, which makes their rates look slightly lower than they are.
- The difference between 16 of 23 and 14 of 15 could still be chance (Fisher test, p about 0.1).
- Fewer flights than in the paper: 14 of 15 is compatible with 92 %, but also with clearly lower rates.
- The time limit of a flight (300 s) is ours; the paper has one without giving the value. No flight reached it.
- The ablation (Fig. 7), the baselines and the real flights are not covered.

## Reviewer note (2026-12-24)

Success, navigation time and planning time were counted again from the console logs of all flights with a separate script: identical for every set and scene. Set 1 and set 2 each have one more flight in map3
that was cut off when the set was stopped (7 failures already reached); it has no verdict and is not counted. Checked in the source: the forced Debug build (`CMakeLists.txt:7`), the unprotected `last_traj_`
in `setStopTimeReplan()`, and the values overwritten in lines 419-421. The criterion is older than the first build. Fisher test for 16/23 against 14/15: p = 0.11.
The result stays **partial**: two of the three scenes agree with Table I, the third fails the criterion in real time, and the baselines are not available.
