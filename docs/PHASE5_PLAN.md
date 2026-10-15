# Phase 5 plan: multi-hypothesis offline cycle and first formal tranche (DRAFT)

**Status: DRAFT for owner review. Not frozen.** It becomes binding only after
the owner approves it and it is committed before the first Phase 5 simulator
start; changes after that point are dated addenda, never edits of the
sections below. Dates are business dates in UTC+8. Written on 2026-10-15;
the ledger held 0 Phase 5 starts (24 authorized).

## 1. Questions

1. Does a successor of the accepted blue agent B2 remove the hidden-center
   failure (Phase 4: 0 of 10 bombs on the corridor family) on synthetic
   scenarios that no candidate was developed or screened on, without fewer
   bombs than B2 in any required pair and without a regression on an
   official map?
2. Which of the offline candidates (section 3) is ready for that test, and
   which are rejected, revised or kept as specialized archive entries?
3. Red: does a successor of R2 raise the wall score without lowering the
   map score? (Only if the offline screening supports a red candidate.)
4. What do the blue candidates do on layouts produced by real red rounds
   (the competition's two-phase interface), compared with synthetic layouts?

## 2. Competition semantics used here

* Red (`place`) and blue (`rescue`) are separate rounds and are scored
  separately (docs/COMPETITION_RULES.md). A red round writes its placed
  bombs to a layout file; a blue round can be started on that file with the
  runner's `--bombs-file`. A **two-phase red-blue matchup is two simulator
  starts** (one red round, one blue round on its layout), never one.
* The red bomb-difficulty term (20 %) is computed by the organizer from
  reference blue agents that are not available locally. It is **not
  computed and not proxied** in any adoption decision; red results report
  map, wall and time components and the partial score (map 50 %, wall 20 %,
  time 10 %) with that term missing. An offline "difficulty against our own
  blue population" may be reported as a development signal only and is
  never called the bomb-difficulty score.
* A low blue score on a layout is not a high red score, and conversely.

## 3. Candidates and frozen arms

| Arm | Code | Status after the offline cycle |
|---|---|---|
| B2 (accepted blue) | `devtools/comparators/p3_067818a` | frozen baseline |
| R2 (accepted red) | `devtools/comparators/p3_067818a` | frozen baseline |
| B3 (rejected, Phase 4) | `devtools/comparators/p4_ce09cb7` | historical comparator |
| B4-S (Phase 5) | `devtools/comparators/p5_dc927bf` | frozen experimental reference |
| B4-N | branch `p5c1/b4n` (B2 + relaxed carry routes) | see section 9 |
| B4-SD | branch `p5c1/b4d` (B4-S + scouting before claiming) | see section 9 |
| B4-SN | branch `p5c1/b4sn` (B4-S + relaxed carry routes) | see section 9 |
| R3-H | branch `p5c1/r3h` (R2, enclosed regions at half weight) | see section 9 |

Candidate branches are local and unpublished. A candidate selected for a
formal start is run as `--agent official` from a clean server checkout of
its branch commit; the frozen arm of the pair is selected from the
comparator package in the same checkout, so both arms run from one commit.

## 4. Partitions

| Partition | Content | Use in Phase 5 |
|---|---|---|
| D, development | Map01-Map05 with every layout used before; Phase 4 C-probe (V1) and C-final (V2) of all families (C-final became development data when Phase 4 stage 2 used it); the `delivery_fixtures` scenarios; offline seeds already inspected, including the B4-S CorridorV1 seed 2 regression | diagnosis, development, regression checks |
| S, screening | generation seeds 11-13 of the seven families (`P5-screen`), layouts `p5s_*` (generator seeds 5fg, family f, generation g), offline seeds 1-2 (blue) and 1-3 (red) | offline elimination of candidates only |
| C-reserve | generation seed 3 (V3) of the seven families, hashes registered in PHASE4_PLAN.md addendum 1 | untouched: no fixture, layout, offline run or outcome; first used, if approved, by the formal tranche below |
| V, later validation | generation seeds 21-23, registered by name only | reserved for a later tranche; not generated |
| Organizer maps | unavailable | no claim |

## 5. Harness and accounting

* Offline approximation (`devtools/simlab/offline_sim.py`) for all offline
  work; it never counts as a simulator start and its results are never
  reported as simulator or competition results.
* Fixture extraction (`devtools/simlab/fixtures.py`) builds a map under
  OpenGL without any simulation step and without an agent; it is not a
  start. Layout generation is agent-free.
* **Every simulator start counts**: a runner invocation that writes a
  `started` ledger entry, including failed, interrupted or deferred-after-
  start rounds. The runner must be invoked with `--phase phase5 --budget 24`
  (its default bucket is `phase4`); before each start the ledger count for
  `phase5` is read and recorded.
* Counts are kept separately: scenario configurations, matched pairs,
  individual agent runs, simulator starts. A pair of instrumented rounds is
  two starts; a two-phase red-blue matchup is two starts.

## 6. Metrics

* Blue, primary: bombs disposed (official count), official blue score,
  completion step. Secondary: mean drone health at the end (official health
  term), drones destroyed, reconciled carry episodes (`carry_episodes.py`),
  maximum and mean controller time, steps per second, termination, brain
  errors.
* Red, primary: map score, wall score, placement completion, submission
  step, partial score (bomb-difficulty term missing). Secondary: solid
  inference counters.
* Offline screening uses the same quantities from the offline approximation
  plus offline-only diagnostics (discovery step, carriers without a route,
  contact kinds); offline health and contact counts are risk indicators of a
  pessimistic contact model, not estimates of the official health term.

## 7. Phase 5 successor rules (proposed; owner approval required)

Blue successor (the Phase 4 rule for B3, extended to the health term):

1. In every required pair, the successor disposes at least as many bombs as
   B2.
2. Over the adoption block, it disposes more bombs than B2 in total.
3. In the regression pair, its official score is at least B2's minus 3
   points.
4. No successor round crashes, reaches the wall-clock limit or reports brain
   errors.
5. Its median steps per second is at least 0.9 times B2's over the block.
6. **Health (new):** in every pair whose official score is not higher than
   B2's, the successor's mean final drone health (0-50, the quantity the
   ledger records) is at most 2.5 below B2's. With ten drones, 2.5 of mean
   health is 25 of 500 health points, 5 points of the health term and 1
   point of the round score. Rationale: the offline candidates move carriers
   more; B3's real corridor round cost 2.4 of mean health (46.6 against
   49.0) and its pocket round with a double grasp 14.1 (34.2 against 48.3).
   A disposal gain that raises the score is not vetoed by this rule. The
   threshold is new and needs owner approval before any start.

Red successor (Phase 4 rule for R3, unchanged): mean wall score higher than
R2's over its pairs, map score at least R2's minus 1 point in every pair, a
map submitted in every round, placement completion not lower in any pair.
The bomb-difficulty term is not used.

No threshold is changed after any formal outcome is seen.

## 8. Stop and sequential rules

* Stop rules of Phase 4 apply: a crash, brain error or harness error stops
  the affected role's rounds until a written diagnosis exists; one
  simulation process at a time; NUMA node 0 only after inspection, never
  node 1; every GPU's compute processes checked; timeouts on every job; no
  sweeps, background jobs or parallel rounds.
* After each completed pair a predetermined decision is recorded:
  CONTINUE (both arms complete, no stop rule triggered, block not finished),
  REJECT (rule 1 fails in a pair, or rule 4), HOLD FOR MORE EVIDENCE (block
  complete, rules hold but rule 2 is not met), ADOPT (block complete and
  every rule holds). REVISE is possible only on development data and makes
  the next formal test a new candidate with a new identifier; the reserve
  pairs used are then spent and not reused as untouched.
* Early stopping never licenses selective reporting: every started round is
  reported.

## 9. Offline cycle results and the proposed first tranche

Offline approximation only; development and screening signals, never
simulator or competition results (details: EXPERIMENTS.md section 11).

### 9.1 Blue, bombs disposed (offline)

| Set (runs per arm) | B2 | B4-N | B4-S | B4-SD | B4-SN | B4-SDN | B4-SDN r2 |
|---|---|---|---|---|---|---|---|
| S, pocket and corridor (24; corridor seeds 1-6, pocket seeds 1-2) | 60 | 60 (seeds 1-2 only) | 111 | 132 | 122 | 147 | 142 |
| S, gpsdark, comdark, clutter (18) | 180 | 180 | 180 | 180 | 180 | 180 | 180 |
| D, corridor V1 and V2, seeds 1-6 (12) | 10 | 6 | 71 | 95 | 74 | 99 | 85 |
| D, Map01-Map05, one layout each (5) | 50 | 50 | 50 | 50 | 50 | 50 | 50 |
| D, 14 layouts produced by real red rounds (14) | 138 | 138 | 138 | 138 | 138 | 138 | not run |

* B4-N alone is B2 wherever B2's carry field reaches the carrier; on the
  hidden-center families B2 never learns the center, so B4-N cannot act there.
  Its relaxed routes are useful only behind a search (B4-SN, B4-SDN).
* B4-SD and B4-SDN scouted in the first steps of the official maps and
  finished Map01-Map03 later than B2 (1514, 758, 845 against 1402, 674, 627
  steps; Map01 offline proxy 88.52 against 90.60). The revision r2 starts
  scouting after 40 steps; it is step for step identical to B2 on Map01-Map05.
* Known adverse case: P4CorridorV1 offline seed 2, where B2's last unloaded
  drone happened to see the center at step 661 and B2 disposed 10 of 10:
  B4-S 9, B4-SN 8, B4-SDN 8, r2 8, B4-N 6. Relaxed routes let several
  carriers enter the corridor together (approach failures 35 against 1,
  crowded carrier pairs 2660 against 949 steps for B4-N against B2).
* Offline health loss (pessimistic contact model, mostly drone-drone) on the
  S hidden families: B2 556, B4-S 1562, B4-SN 1524, B4-SDN 1923, r2 1973
  points over 24 runs. The only real-simulator reference (B3's corridor
  round) cost 2.4 of mean health.

### 9.2 Red (offline, official scorers on fixture truth)

R3-H against R2: mean wall score 84.56 against 85.35 on Map01-Map05 (15
runs), 58.92 against 60.31 on development red maps (12), 63.17 against 62.90
on screening red maps (18; higher in 7 runs, lower in 10); mean map scores within
0.4 of R2's in every group. R3-H passes the screening rule nominally but shows no
material effect; it is archived and not proposed for a start.

### 9.3 Shortlist and archive

| Candidate | Disposition |
|---|---|
| **B4-SDN r2** (`p5c1/b4sdn2` 01ac0d0, `blue.py` SHA-256 4257a6877fb5909c...) | proposed for the first tranche |
| B4-SN (`p5c1/b4sn` 7a3049d) | retained, archive (simpler alternative; smaller hidden-center gain, identical to B2 on official maps) |
| B4-S (`p5_dc927bf`) | frozen experimental reference |
| B4-SD, B4-SDN (unrevised) | superseded by r2 (start-up cost on official maps) |
| B4-N | component only (inert alone) |
| R3-H | archived (no material effect) |

### 9.4 Proposed first tranche (6 starts; owner approval required)

Arms: B2 = `devtools.comparators.p3_067818a.shell:EodRescueDrone`; candidate
= B4-SDN r2 as `--agent official`, both from one clean server checkout of
the tranche commit (the candidate branch plus this plan, frozen). Frozen arm
first in each pair. Runner: `--phase phase5 --budget 24`, instrumented,
competition mode, truth log on.

| Order | Id | Arm | Scenario | Partition | Layout (profile, generator seed) | Seed |
|---|---|---|---|---|---|---|
| 1 | T1-a | B2 | P4CorridorV3 | C-reserve | uniform, 312 | 712 |
| 2 | T1-b | B4-SDN r2 | P4CorridorV3 | C-reserve | same file | 712 |
| 3 | T2-a | B2 | P4PocketV3 | C-reserve | uniform, 311 | 711 |
| 4 | T2-b | B4-SDN r2 | P4PocketV3 | C-reserve | same file | 711 |
| 5 | T3-a | B2 | Map01 (regression pair) | B, new layout on an official map | uniform, 131 | 731 |
| 6 | T3-b | B4-SDN r2 | Map01 | B | same file | 731 |

* **Before T1, and only after approval:** extract the two C-reserve
  fixtures (agent-free; their specification hashes `6af90d52fdb6` and
  `a7dbe516a367` are registered in PHASE4_PLAN.md addendum 1), generate the
  three layouts, record every SHA-256 in a dated addendum, commit the plan,
  verify the server checkout is clean at that commit, and read the
  `phase5` ledger count (must be 0).
* **Why these pairs.** T1 tests the main claim on a corridor variant no
  candidate has seen (B2: 0 of 10 in both real corridor rounds and in every
  offline corridor run without a lucky early sighting). T2 covers the regime
  where the previous successor B3 failed in the simulator (pocket: two
  drones on one bomb, mean health 34.2) and where r2's offline completion
  time is mixed (faster than B2 in 9 of 12 runs, slower in 3). T3 is the
  regression pair on the official map with the shortest step limit, where
  the unrevised scouting cost time offline.
* **Decisions after each pair** (section 8): fewer bombs than B2 in a pair,
  a crash, a brain error or the wall-clock limit stops the block (REJECT or
  stop rule); otherwise CONTINUE. After T3: every rule of section 7 holds:
  ADOPT (eligible; adoption remains the owner's decision); rules 1 and 3-6
  hold but not rule 2: HOLD; otherwise REJECT.
* **What it can decide.** Whether the offline hidden-center gain transfers
  to the simulator on unseen synthetic geometry without a pocket or
  official-map regression. It cannot establish statistical significance,
  performance on the organizer's maps, or the size of the effect.
* **Main risks.** The CorridorV1-seed-2 pattern (B2 finding the center
  early by chance) would fail rule 1; corridor congestion with relaxed
  routes; health loss of searching carriers (rule 6); worst-case controller
  time (offline maximum 23.3 ms against 17.6 ms for B2).
* **Budget.** 6 of 24 starts; 18 remain. No red start is proposed. C-reserve
  scenarios of the other five families stay untouched.

## 10. Limitations

* The synthetic families were designed around known mechanisms; they are a
  stress test, not a sample of the organizer's maps.
* The offline approximation reproduces measured kinematics and sensors but
  not rigid-body contact; candidates that change routes near walls (B4-N)
  can behave differently in the simulator, which is why a formal tranche is
  needed before any adoption.
* With at most three pairs per block, no statistical significance can be
  claimed; results are engineering evidence for a decision under a
  preregistered rule.
