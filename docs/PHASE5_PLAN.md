# Phase 5 plan: risk-first simulator validation of the offline portfolio (DRAFT, revision 2)

**Status: DRAFT for owner review. Not approved and not frozen.** It becomes
binding only after the owner approves it and it is committed, marked frozen,
before the first Phase 5 simulator start; changes after that point are dated
addenda, never edits of the sections below. Dates are business dates in
UTC+8. Revision 2 was written on 2026-10-15 after an independent audit of
the first offline cycle (section 11); the ledger held 0 Phase 5 starts
(24 authorized).

**Changes from revision 1** (the draft committed with the offline cycle):

* The six-start first tranche, which began on the untouched C-reserve, is
  withdrawn. Simulator work is now staged (section 7): a two-start
  development-risk pilot (Level 1), and only after its review further blocks
  under separately approved protocols (Level 2 and later). The C-reserve is
  locked until a candidate and protocol are frozen (section 4).
* The health rule (rule 6) is universal instead of conditional on the score,
  with a destroyed-drone clause, a collision-loop criterion calibrated on
  existing rounds, and an ambiguity band (section 9).
* The account of the known adverse offline case (CorridorV1, offline seed 2)
  is corrected: the congestion figures quoted for it belong to B4-N, not to
  B4-SDN r2, whose deficit has a different mechanism (section 11.3).
* Decision labels distinguish pilot outcomes from validation and adoption
  (section 10).

## 1. Questions

1. **Level 1 (development risk).** In the real simulator, on the development
   corridor configuration where frozen B2 disposed nothing (Phase 4 round
   V-C2), does B4-SDN r2 run without reliability failures, without fewer
   disposals than B2, and within the fleet-safety limits of section 9? This
   is a risk test, not an adoption test.
2. **Level 2 and later (only after Level 1 is reviewed).** Does the offline
   hidden-center gain transfer to the simulator on configurations where B2
   works, on an official map with a new layout, and finally on the locked
   C-reserve, without a regression in any required pair?
3. **Red.** No red candidate is proposed (R3-H showed no material offline
   effect, section 11.4); no red start is planned.
4. **Cross-role.** Blue on layouts written by real red rounds is evaluated
   offline only (section 11.4); no start is planned for it.

## 2. Competition semantics used here

* Red (`place`) and blue (`rescue`) are separate rounds and are scored
  separately (docs/COMPETITION_RULES.md). A two-phase red-blue matchup is two
  simulator starts (one red round, one blue round on its layout), never one.
* The red bomb-difficulty term (20 %) needs organizer reference agents; it is
  not computed and not proxied in any decision.
* A low blue score on a layout is not a high red score, and conversely.

## 3. Candidates and frozen arms

Identities are full Git SHAs of the current history and SHA-256 of the files
the simulator loads. `official` is the submission entry point
(`solutions/my_drone_eval.drone_class_for_mode`, SHA-256 `a70d78bb...`),
which loads the package `solutions/eod`.

| Arm | Code | Identity | Status |
|---|---|---|---|
| B2 (accepted blue) | `devtools/comparators/p3_067818a` | source `aed110c31b7e4bcb92ccdcea1a5e81e979a6359f`; `blue.py` `f6520abd3ea8101b...`; 16 files equal to the manifest | frozen baseline |
| R2 (accepted red) | same package | `red.py` `65e14788058469cc...` | frozen baseline |
| B3 (rejected, Phase 4) | `devtools/comparators/p4_ce09cb7` | source `d71b3274f13a06f1cfeaa262c1cec38ae3f1431c`; 16 files equal | historical comparator |
| B4-S | `devtools/comparators/p5_dc927bf` | source `dc927bf8e1e0c1ac1772a61061851bd24ffed995`; `blue.py` `2fb13f03d0fa15fc...`; 16 files equal | frozen experimental reference |
| **B4-SDN r2** | branch `p5c1/b4sdn2` | `01ac0d0d9c03d87773734d00aa95fa825cc044a1`; `blue.py` `4257a6877fb5909c3870d6687d1c08fd3c449fb601d4d95e1b28c37b1b38fd87`; package tree `c08e682a94d66676778d7961d8fa0cd5da17d8ec` | Level 1 candidate |
| B4-SN | branch `p5c1/b4sn` | `7a3049d223490edae644c78d0416d214aea86fa3`; `blue.py` `e910028d...` | retained (simpler fallback), not proposed |
| B4-SD, B4-SDN | `p5c1/b4d` `33eceee665fdfc149f5fd3e0f709d9afc7ec2ed6`, `p5c1/b4sdn` `3f728467e5f88701c2f0c0cab80e8d5cec7a6c84` | `blue.py` `265186c9...`, `df1b0aef...` | superseded by r2 |
| B4-N | `p5c1/b4n` `bb8de0ae8d8dc544afc455c6703be7845c920a79` | `blue.py` `59a9c864...` | component only |
| R3-H | `p5c1/r3h` `8027a3a6062ce07e72825ecb301f51cd5c067210` | `red.py` `4617e0a7...` | archived |

B4-SDN r2 differs from frozen B2 in `blue.py` only (every other file of the
package has B2's SHA-256). At the candidate commit the Git tree of
`devtools/comparators/p3_067818a` is `6436adda5c9458a67532a2af2f02d23d05f8721a`,
of `devtools/simlab` `5e38d242c8ba2638d18c5c17280d5bd4d58bcc2c` and of the
framework `src/swarm_rescue/simulation` `96fb08b3d1558bde018c28fc601777c37e45322e`,
each identical at `main`. Candidate branches are local and unpublished.

**Running both arms from one commit.** The frozen tranche commit (section 8)
contains the candidate as `official` and B2 as the comparator package. A
clean common commit does not by itself show which code each selector loads,
and the runner records the selector string, not the loaded files. Before
each start the selector is therefore resolved on the server at that commit
and the SHA-256 of every module file it loads is recorded and compared with
the table above; a mismatch stops the start.

## 4. Partitions

| Partition | Content | Use in Phase 5 |
|---|---|---|
| D, development | Map01-Map05 with every layout used before; the C-probe (generation seed 1) and C-final (seed 2) scenarios of all families with their Phase 4 layouts; `delivery_fixtures`; every offline seed inspected so far | diagnosis, development, the Level 1 pilot, Level 2 development pairs |
| S, screening | generation seeds 11-13 (`P5-screen`), layouts `p5s_*`, offline seeds 1-6 | offline elimination only; **no longer blind for B4-SDN or r2** (section 11.2) |
| B, new layouts on official maps | a new layout on an official map, its generator seed registered before generation | Level 2 regression pair |
| C-reserve (locked) | generation seed 3 (V3) of the seven families; specification hashes registered in PHASE4_PLAN.md addendum 1 | locked validation data (below) |
| V, later validation | generation seeds 21-23, registered by name only | not generated |
| Organizer maps | unavailable | no claim |

**C-reserve lock.** Until a candidate and its protocol are frozen for
validation and the earlier levels have passed: no V3 fixture is extracted,
no V3 layout is generated (not even for inspection), nothing is run on V3
and no V3 outcome is read; no candidate is tuned against V3, no V3 seed is
chosen by any outcome, and V3 is never moved into another partition by
renaming. The registered specification hashes and scenario names may be
consulted for planning. Once a reserve scenario has been used for a formal
validation, its results cannot serve as independent validation evidence for
an adaptively revised successor, and repeated use is never described as
untouched-holdout validation.

## 5. Harness and accounting

* The offline approximation (`devtools/simlab/offline_sim.py`) never counts
  as a simulator start, and its results are never reported as simulator or
  competition results. Fixture extraction and layout generation are
  agent-free and not starts.
* **Every simulator start counts**: a runner invocation that writes a
  `started` ledger entry, including failed, interrupted or crashed rounds.
  A start deferred by the occupancy gate before the runner is invoked writes
  no entry and is not a start. The runner is invoked with
  `--phase phase5 --budget 24` (its default bucket is `phase4`) and with the
  runs root of the server clone that holds the authoritative ledger, never
  from a worktree with its own `_local/runs` (that would be a fresh, empty
  ledger). Before each start the ledger's SHA-256 and its `phase5` count are
  recorded; after it, one `started` and one `finished` line must have been
  appended. A pair is two starts.
* Counts are kept separately: scenario configurations, matched pairs,
  individual agent runs, simulator starts.

## 6. Metrics and score definitions

* **Official blue score** (`ScoreManager.compute_score`):
  0.6 x disposal % + 0.2 x health % + 0.2 x time %. Disposal % is disposed
  over placed bombs. Time %: 100 at or before half the step limit, linear to
  0 at the limit, 0 for a crashed round. Health % is the mean health over
  **all** initial drones divided by the initial health 50 (a destroyed drone
  counts 0); no map or scenario used here has a return area, so every drone
  counts wherever it ends. Hence one point of mean health is 0.4 score
  points, and 2.5 points of mean health are 1.0 score point (25 health
  points over ten drones).
* **Health is wall-clock dependent.** A drone loses one point per contact
  with a wall or a drone at most once per wall-clock second (one timer shared
  by both contact kinds; `drone_abstract.collide_wall`, `collide_drone`;
  D17). The same contact pattern therefore costs more health on a slower
  host, and repeated rounds with identical trajectories can differ in health
  (Phase 1 probes). Health is compared only between arms of one pair run in
  the same session on the same host, and both arms' steps per second are
  reported beside it.
* **Blue, primary:** bombs disposed (official), official score and its three
  components, completion step. **Secondary:** mean final health, destroyed
  drones, per-drone health loss and its largest loss in any 1000-step window
  (truth log), reconciled carry episodes (`carry_episodes.py`), controller
  time per drone-step (mean and maximum, instrumented rounds), steps per
  second, elapsed wall-clock time against the limit, termination, brain
  errors.
* Offline screening uses the same quantities from the offline approximation;
  its health uses a step-based cooldown and a pessimistic contact model and
  is a risk indicator, not an estimate of the official health term.

## 7. Staged design

| Level | Content | Starts | Authorization |
|---|---|---|---|
| 1 | development-risk pilot: one matched pair on the CorridorV1 development configuration (section 8) | 2 | this plan, once approved and frozen |
| 2 | matched development pairs where B2 works (proposed: the PocketV2 configuration of Phase 4 round S2-2) and one regression pair on an official map with a new layout (proposed: Map01) | at most 4 | a separate owner-approved protocol after the Level 1 review |
| 3 | locked validation on the C-reserve (CorridorV3, PocketV3), candidate and protocol frozen beforehand | at most 4 | a separate owner-approved protocol after Level 2 |
| 4 | native competition-mode compatibility of the candidate | 1 | only if adoption is to be proposed |

At most 11 of the 24 starts are foreseen; the rest is not allocated. A level
uses only the starts needed for its decision. No level is authorized by the
outcome of an earlier one; each needs the owner's approval.

## 8. Level 1: the development-risk pilot

**Why this configuration.** The known adverse offline case is P4CorridorV1
with the layout `p4_P4CorridorV1_uniform_n10_s112` and offline seed 2. The
offline seed is the offline approximation's own random stream; it is not a
simulator configuration and cannot be reproduced in the simulator. The
geometry and the bomb layout can: the offline fixture's specification hash
equals that of Phase 4 round V-C2 (P4CorridorV1, the same layout file,
simulation seed 412), the only simulator round on that geometry. The pilot
repeats V-C2's configuration with both arms. **Loss of comparability,
disclosed:** in V-C2 frozen B2 disposed 0 of 10, so the chance early
discovery that let B2 dispose 10 of 10 in offline seed 2 is not expected,
and the pilot cannot make rule 1 bind against a working B2 (that is Level
2's role). What it tests is the rest of the adverse case: the candidate's
own delivery, its stalls, its contact damage and its controller cost on
this geometry under real contact physics.

| Item | Value |
|---|---|
| Scenario | `P4CorridorV1` (custom geometry from framework elements, generation seed 1, partition C-probe, development; the center's north face is reached through a corridor 82 px wide and 201 px long), specification SHA-256 `5febb44d59d5a2964d8bb701502651cc3d662063afbbf1efcf3a46df31c2df81`, recomputed at the candidate commit |
| Layout | `p4_P4CorridorV1_uniform_n10_s112.json` (uniform profile, generator seed 112, 10 bombs), SHA-256 `395f6b52f75efac7222c3c58172361b086b39f1c8c10ef715aae5e61d2429e7a` |
| Simulation seed | 412 (seeds `random` and `numpy.random` before the map is built) |
| Settings | rescue, 10 drones, competition mode, instrumented (truth log), not native; step limit 5000, wall-clock limit 180 s |
| L1-a (first) | B2: `--agent devtools.comparators.p3_067818a.shell:EodRescueDrone` |
| L1-b (second) | B4-SDN r2: `--agent official` |
| Commit | the frozen tranche commit: the candidate branch plus this plan marked frozen; package tree `c08e682a...` and comparator tree as in section 3 |
| Budget | `--phase phase5 --budget 24`; ledger 0 before, 2 after; 22 remain |

**Historical reference, not reused as an arm.** V-C2 (Phase 4 round 5):
B2 as `official`, 0/10 at the step limit, mean health 48.6, score 19.44
(disposal 0, health 97.2, time 0), 78.4 steps per second, controller
0.677 ms mean and 28.09 ms maximum per drone-step. Its framework, runner,
truth logger, round wrapper, B2 code and scenario specification are
byte-identical to those of the candidate commit `01ac0d0` (only the
screening-seed registry of `p4_scenarios.py` and the post-hoc
`carry_episodes.py` changed); the tranche commit adds documents only.
It is still not reused as the B2 arm: it loaded B2 through the entry point,
not through the comparator package; its health is wall-clock dependent and
belongs to another session; and repeating it is the only way to detect a
drift of the host or environment before the candidate's start is spent.

**L1-a integrity check (before L1-b).** L1-a must reproduce V-C2: 0 bombs
disposed, 5000 steps, termination `step_limit`, no crash or harness error,
and mean health within 1.0 of 48.6. Otherwise L1-b is not started, the pilot
is `PILOT_INCONCLUSIVE` (measurement integrity), and a written diagnosis is
required before any further start (one start used).

**L1-b criteria.**

* F1, reliability: the round finishes; no crash, harness error, brain error
  or wall-clock-limit termination; elapsed wall-clock time at most half the
  180 s limit (V-C2 used 35 %).
* F2, disposals: L1-b disposes at least as many bombs as L1-a.
* F3, fleet safety (rule 6, section 9): mean final health at most 2.5 below
  L1-a's; no more destroyed drones than L1-a; no collision loop.

**Pilot labels.** `PILOT_FAIL`: F1 or F2 fails, or F3 fails outside the
ambiguity band. `PILOT_INCONCLUSIVE`: the integrity check fails; a required
measurement is missing (record, truth log or agent reports); or the health
difference lies in the ambiguity band. `PILOT_PASS` otherwise. Steps per
second, controller time, the official score and every component, the
disposal steps, the carry reconciliation and the discovery of the center
(which drone, when, from the truth log) are reported for both arms but do
not decide the pilot: with B2's carriers waiting near their start area for
most of the round, the pair is not a comparable throughput condition (B3's
corridor round ran at 0.89 of B2's steps per second, with 1.25 times B2's
controller time per drone-step; how much of the gap was simulation load was
not separated), and throughput is judged over the adoption block (rule 5).

**What the pilot cannot show.** Any effect size, any statistical
significance, transfer to other geometries or to the organizer's maps, or
eligibility for adoption. A `PILOT_PASS` is never reported as adoption.
Offline, small code changes alone moved single corridor runs by up to 5
bombs (section 11.3), so one simulator pair is weak evidence about
disposals in either direction.

**Before L1-a, in this order (each recorded; any failure stops):**

1. The owner approves this plan, including rule 6, the collision-loop
   criterion, the ambiguity band, the pilot labels and the pair above.
2. The tranche commit is made by forward commits only (the candidate branch,
   the plan commits, this plan marked frozen), passes the local commit
   gates, and is not published as part of the pilot.
3. The server clone that holds the ledger is checked out at that commit;
   `git status --porcelain` is empty.
4. Identity probe on the server at that commit: both selectors resolved, the
   SHA-256 of every loaded module file equal to section 3; the scenario
   specification hash and the layout file hash equal to the table above.
5. The full test suite and the submission checker pass on the server at that
   commit.
6. Ledger: its SHA-256 recorded, `phase5` count 0.
7. Occupancy gate: every node-0 CPU and every GPU idle; the EGL device
   resolves to the recorded GPU. A busy host defers the start (no ledger
   entry).
8. After L1-a: one `started` and one `finished` line appended, the integrity
   check evaluated and recorded, before L1-b is started.

**Responses to the pilot outcome (predeclared).**

* `PILOT_PASS`: no further start follows automatically. A Level 2 protocol
  (at most 4 starts: the PocketV2 development pair of round S2-2, where B2
  disposed 10 of 10 at step 1746 with mean health 48.3 and B3 failed, so
  rule 1 can bind; and a Map01 regression pair on a new layout whose
  generator and simulation seeds are registered before generation) is
  proposed for approval only if L1-b disposed at least one bomb. 22 starts
  remain.
* `PILOT_FAIL`: r2 is `CANDIDATE_REJECTED` for adoption under this protocol
  and retained as development evidence. Simulator use stops; the failure is
  diagnosed offline from the pilot's truth log. There is no automatic switch
  to B4-SN or to a revision; any successor needs a new identity, tests,
  offline evidence and a new preregistered comparison. 22 starts remain.
* `PILOT_INCONCLUSIVE`: no further start until a written diagnosis exists. A
  repeat of the pilot is a new owner decision and costs two further starts;
  the inconclusive pair is reported and not replaced.

## 9. Successor rules for the adoption block (proposed; owner approval required)

The adoption block is the set of mandatory pairs fixed by the Level 2 and
Level 3 protocols before their first start; the Level 1 pair is reported
with it but not pooled. Blue successor rules, anchored on Phase 4
(PHASE4_PLAN.md section 8):

1. In every mandatory pair the candidate disposes at least as many bombs as
   B2. A completed mandatory pair with fewer disposals fails the candidate's
   adoption protocol; a higher total cannot override it.
2. Over the adoption block it disposes more bombs than B2 in total.
3. In the regression pair its official score is at least B2's minus 3
   points (Phase 4 scope). Extending the 3-point tolerance to every
   mandatory pair would be a new owner decision; it is not part of this
   draft.
4. No candidate round crashes, reaches the wall-clock limit, reports brain
   errors (the shell's error count in the agent reports) or trips the
   framework's invalid-command check (which raises).
5. Its median steps per second over the block is at least 0.9 times B2's.
6. **Fleet safety (new, universal; departs from Phase 4, which reported
   wall-clock-dependent health without testing it).** In every mandatory
   pair: (a) the candidate's mean final health over all initial drones is
   at most 2.5 below B2's; (b) no more of its drones are destroyed than of
   B2's; (c) no candidate drone shows a collision loop, defined as a loss of
   10 or more health points within any 1000-step window. Rule 6 applies
   whatever the score: a disposal gain does not offset it.
   * *Units.* 2.5 points of mean health are 1.0 point of the official score
     (section 6).
   * *Ambiguity band.* Because health depends on wall-clock timing, a
     difference within 0.5 of the 2.5 bound (from 2.0 to 3.0) is
     inconclusive, not pass or fail. The band width is a judgment (each
     contact episode can shift by one point with the timing phase; five such
     shifts move the mean by 0.5), not a measured noise level.
   * *Calibration of (c), measured before registration.* Over the 55 real
     rescue rounds of Phases 1-4 with a truth log, the largest loss of one
     drone within 1000 steps was at most 5 for B2 (its 20 instrumented
     rounds of Phases 3-4), at most 8 for every other round, and 14 in the
     one known collision loop (B3, P4PocketV2, two drones on one bomb). The criterion
     therefore flags 0 of the 54 rounds without a known loop and flags the
     known loop.
   * *Measurement integrity.* Rule 6 is evaluated only on a pair whose two
     records, truth logs and agent reports are complete; otherwise the pair
     is inconclusive, never passed.

Red successor rule (Phase 4, unchanged; no red start is planned): mean wall
score higher than R2's over its pairs, map score at least R2's minus 1 point
in every pair, a map submitted in every round, placement completion not
lower in any pair.

No threshold is changed after any formal outcome is seen.

## 10. Decision labels and stop rules

| Label | Meaning |
|---|---|
| `PILOT_PASS` | no Level 1 criterion failed; eligible to be proposed for Level 2 |
| `PILOT_FAIL` | a Level 1 criterion failed |
| `PILOT_INCONCLUSIVE` | evidence insufficient or a measurement invalid |
| `VALIDATION_PASS` | every gate of a frozen validation protocol satisfied |
| `VALIDATION_FAIL` | at least one mandatory frozen gate violated |
| `CANDIDATE_RETAINED` | kept for future work, not adopted |
| `CANDIDATE_REJECTED` | ineligible under the current protocol |
| `ADOPTION_PROPOSED` | every applicable gate passed; the owner decides |

* A crash, brain error or harness error stops the affected role's starts
  until a written diagnosis exists. One simulation process at a time; NUMA
  node 0 only after inspection, never node 1; every GPU's compute processes
  checked; a timeout on every job; no sweeps, background jobs or parallel
  rounds.
* After each start a predetermined decision is recorded before the next one.
  Early stopping never licenses selective reporting: every start is
  reported.
* A revision of a candidate after any formal outcome makes a new candidate
  with a new identity and a new preregistered comparison; development
  failures are disclosed with any later recommendation.

## 11. Offline cycle 1: results and audit corrections

Offline approximation only: development and screening signals, never
simulator or competition results (details: EXPERIMENTS.md section 11).

### 11.1 Blue, bombs disposed (offline)

Recomputed from the 695 raw records by an independent aggregation (section
11.5); every total below matches revision 1.

| Set (runs per arm) | B2 | B4-N | B4-S | B4-SD | B4-SN | B4-SDN | B4-SDN r2 |
|---|---|---|---|---|---|---|---|
| S, pocket and corridor (24; corridor seeds 1-6, pocket seeds 1-2) | 60 | 60 (12 runs, seeds 1-2) | 111 | 132 | 122 | 147 | 142 |
| S, gpsdark, comdark, clutter (18) | 180 | 180 | 180 | 180 | 180 | 180 | 180 |
| D, corridor V1 and V2, seeds 1-6 (12) | 10 | 6 | 71 | 95 | 74 | 99 | 85 |
| D, Map01-Map05, one layout each (5) | 50 | 50 | 50 | 50 | 50 | 50 | 50 |
| D, 14 layouts produced by real red rounds (14) | 138 | 138 | 138 | 138 | 138 | 138 | not run |

* Against B4-S on the D corridor runs r2 disposed more in 6, the same in 2
  and fewer in 4 (85 against 71); the unrevised B4-SDN disposed 99. The D
  runs informed the r2 revision and S is no longer blind for it (11.2), so
  no offline set is an independent test of r2.
* B4-N alone equals B2 wherever B2's carry field reaches the carrier.
* r2 is step for step identical to B2 on Map01-Map05 (offline).

### 11.2 Adaptivity

B4-SDN and offline seeds 3-6 on the S corridor variants were added after
the first screening wave; r2 followed development evidence. The screening
plan was amended twice (three registered digests). Every r2 result is
therefore adaptive development evidence.

### 11.3 The adverse case P4CorridorV1, offline seed 2 (corrected)

Offline, B2 10 of 10 (an unloaded drone saw the center at step 661;
disposals at 1147-4808, the last one 192 steps before the limit), B4-S 9,
B4-SD 8, B4-SN 8, B4-SDN 8, r2 8, B4-N 6. Two different mechanisms:

* **B4-N (demonstrated offline).** B4-N is B2 until B2's field gives a
  carrier no route: same discovery (step 662), same disposals through the
  fourth (1652). Then four carriers followed relaxed routes and never
  delivered: approach failures 35 against 1, crowded carrier-pair steps
  2660 against 949, blocked terminal decisions 3906 against 798. These are
  the congestion figures revision 1 quoted; they are B4-N's.
* **r2 (partly resolved).** r2 discovered the center at step 763 (a
  carrier) and was ahead of B2 through its sixth disposal (2106 against
  2392), behind from the seventh (2813 against 2633; eighth 3922 against
  3608), and disposed nothing after step 3922. Its two remaining carriers,
  carrying from steps 800 and 900 to the end, knew the center but never
  found the corridor to its open north face: they alternated between B2's
  carry goals and B4-S's view seeking around the walled west, south and
  east sides (closest sampled approach 140-146 px, positions sampled every
  50 steps), with 9 and 12 empty view positions; one of them never used a
  relaxed route. Crowding was lower than B2's (863 against 949 pair-steps)
  and approach failures 2 against 1. With the relaxed fallback disabled
  (checkpoint-C ablation, otherwise identical code), seed 2 gave 9 instead
  of 8; over the 12 development corridor runs the variant disposed 84
  against r2's 85 (more in 4, equal in 3, fewer in 5) with per-run swings of
  up to 5 bombs either way, so the one-bomb difference is not attributable.
  The demonstrated part of r2's deficit is approach discovery around a
  walled center (carriers that know the center but not its open face), not
  corridor congestion. Why B2's carriers eventually found the opening in
  this run is not established; one offline run cannot separate chance from
  mechanism.
* **Consequence for the candidate.** Inside r2 the relaxed-route component
  shows no measurable net offline effect (84 against 85 bombs, 1164 against
  1207 health points lost), while it carries the margin risk of section 13.
  This weakens the case for B4-N as part of the candidate; it is reported to
  the owner rather than acted on, because a candidate without it would be a
  new identity needing its own tests and screening.
* **Relevance to the simulator.** The seed-2 event is offline-only: in the
  simulator on the same geometry and layout (V-C2) B2 disposed nothing.

### 11.4 Health, runtime, red, cross-role

* Offline health loss on the S hidden families (24 runs per arm): B2 556,
  B4-S 1562, B4-SN 1524, B4-SDN 1923, r2 1973 points. Decomposed by contact
  kind, r2's excess over B4-S is unloaded drone-drone contact (881 against
  436 points; D corridor and pocket: 1003 against 386), while carrier
  contact is similar (1055 against 1088; 653 against 645). B4-SN, without
  scouting, stays at B4-S's level (439). Offline, the extra damage follows
  the scouting component, not carriers in corridors. Real-simulator
  references: B3's corridor round cost 2.4 of mean health against B2 (46.6
  against 49.0), its pocket round with a double grasp 14.1.
* Offline controller time per drone-step, maximum over all records of an
  arm: B2 18.2 ms (73 records), r2 23.3 ms (71; P4CorridorV2 seed 6); mean
  of means 0.73 against 0.82 ms.
* Red: R3-H against R2, mean wall score 84.56 against 85.35 on Map01-Map05,
  58.92 against 60.31 on development red maps, 63.17 against 62.90 on
  screening red maps (higher in 7 runs, lower in 10); map scores within 0.4.
  No material effect; archived.
* Cross-role: on the 14 layouts written by real red rounds every tested arm
  disposed 138 of 140; this does not discriminate between the arms and is no
  evidence that they behave identically.

### 11.5 Audit of the offline evidence (checkpoint C)

* **Records.** 695 records in 44 attempt directories, every one with exit
  status 0 and a non-empty output: 559 blue runs on named scenarios, 28 blue
  development probes on unit fixtures (on modified trees, outside every
  table), 108 red runs. Blue: 38 scenario-layout specifications on 28 maps,
  offline seeds 1-6, 85 configurations, 8 arms; no configuration was run
  twice for the same arm; r2 has 59 matched configurations with B2. Every
  attempt behind the tables records a clean tree and the agent file hashes,
  which equal the branch tips' agent code for every candidate.
* **Tests.** Full suites: main 301 passed (at 5629a0a, whose code equals
  dcb7820's), r2 316 passed at 01ac0d0 on a clean worktree; an import probe
  confirmed that the worktree's own `blue.py` is loaded, not the installed
  package. The full suites of B4-N, B4-SD, B4-SN and R3-H each failed one
  fixture-set test at their parent commits; the test-only fix on each tip
  was not rerun in a full suite. Planted mutants: the first attempt was void
  (baselines failed on a fallback import), the second caught 12 of 12 with
  passing baselines; none of them targeted r2. Three further mutants of r2
  itself (grace removed, relaxed fallback off, scouting off) were each
  caught by r2's own tests, with the unmutated baseline passing.
* **Ablation (development data only, 13 offline runs).** An exact rerun of
  r2 on CorridorV1 seed 2 reproduced its record (8 disposed, 108 health
  lost, identical disposal steps); r2 with the relaxed fallback disabled on
  CorridorV1 and CorridorV2, offline seeds 1-6: section 11.3 and
  EXPERIMENTS.md section 11.6.
* **Holdout.** No V3 fixture, layout, run or outcome exists; the fixture
  test refuses V3 fixtures; no record names a reserve scenario.

### 11.6 Open items

* Before the pilot: the full suite, the submission checker and the identity
  probe at the frozen tranche commit (section 8).
* The B4-SN full suite at its tip, if B4-SN is ever proposed.

## 12. Next offline cycle (priorities; not started)

Bounded, falsifiable, offline only, after the Level 1 review; no second
broad search.

1. **H5-04, fleet contact and approach discovery (blue, first).** Revised by
   the audit: offline, r2's extra damage is unloaded drone-drone contact
   during scouting, and its corridor deficit is carriers that know the
   center but not its open face; the narrow-passage congestion form is
   demonstrated only for B4-N alone. Measure per run: contacts by kind and
   brain state, passage occupancy and opposing-direction encounters, carrier
   waiting and yielding, per-drone damage concentration, view-seek cycles
   without a face (and whether the open face had been observed by any
   teammate), center-discovery step, delivery completion and controller
   cost. Falsifier: if the pilot's truth log shows real damage within B2's
   range and no stalled carriers, the hypothesis loses its priority. No
   traffic-coordination system is built without a causal finding.
2. **H5-08, red placement deficit (red, second).** On the mixed family R2
   placed 6-24 points below a greedy reference on its own map in 5 of 6
   runs. A per-decision counterfactual separates insufficient mapping,
   target ranking, inventory exhaustion, incomplete placement, travel time,
   premature submission and geometry. Frozen R2 is not altered; a red
   candidate needs its own baselines and adoption rule.
3. **B4-SN (fallback, archive).** Simpler (no scouting) and closer to B4-S's
   offline damage; it is not substituted automatically after any outcome.

## 13. Limitations

* The synthetic families were designed around known mechanisms; they are a
  stress test, not a sample of the organizer's maps.
* The offline approximation does not model rigid-body contact; its
  wall-clock-free health model is pessimistic and differently timed.
* The relaxed planner keeps cell centres at least about 17 px from mapped
  obstacles, while the controller drives a carrier only where about 29.6 px
  of half-width are clear (`motion.drive`); a relaxed route can therefore
  lead a carrier into a passage the controller will not traverse, where it
  stalls until a re-plan. Physical traversability is not shown by an open
  cell in the relaxed grid.
* With one pair at Level 1 and at most a few pairs per later level no
  statistical significance can be claimed; results are engineering evidence
  for decisions under preregistered rules.
