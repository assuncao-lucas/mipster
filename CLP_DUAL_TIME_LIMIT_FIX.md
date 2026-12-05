# Clp dual simplex ignores the time limit after a failed refactorization

Branch: `fix/clp-time-limit-check` (from `master` at `e72abbc6`).
Status: **implemented, not yet tested.** Section 5 has the test plan, which is still to do.
This file is a working note for the fix. Drop it, or fold it into the PR description,
before the PR is merged.

## 1. Symptom

An LP solve with a time limit (`setMaximumWallSeconds`) can run past its deadline
indefinitely, so the whole MIPster run never stops.

It was seen in a Kernel Pump benchmark on 2026-12-02, with branch
`feature/kernel-pump-heuristic` (PR #6) and 6 runs in parallel on Windows/MinGW64. Runs
were killed by a watchdog at time limit + 900 s:

- **Structured sets:** 20 of 300 runs. These were 10 R-STOP-DP instances at 900 s and
  10 TTP-PV instances at 300 s, 3 seeds each. All 20 had the Kernel Pump enabled.
- **MIPLIB 2017 at 300 s:** 10 OVERTIME runs with the default settings and 8 with
  `-kernelPump on`. So the hang is not specific to the Kernel Pump.
- **Not reproducible in isolation.** The same run alone on an idle machine finishes on
  time. Under load, wall-clock budgets change which bases are reached.

gdb attached to 6 hung processes, twice each, 60 s apart. All 12 backtraces show the
same stack:

```
mingw_gettimeofday
ClpSimplex::internalFactorize
ClpSimplexDual::statusOfProblemInDual
ClpSimplexDual::gutsOfDual
ClpSimplexDual::dual
ClpSimplex::dual
OsiClpSolverInterface::crunch
OsiClpSolverInterface::resolve
CbcHeuristicKernelPump::solveSubproblemWithFeasibilityPump   (the caller; any resolve() can hit this)
```

## 2. Root cause

Commit `f6a2994f` ("Fix silent time-limit overrun in LP factorization retry loops")
made `ClpSimplex::internalFactorize()` behave differently once the wall-clock deadline
has passed. It now refuses to factorize: it sets `problemStatus_ = 3` and returns `-1`
**immediately**. The same commit guarded the primal side
(`ClpSimplexPrimal::statusOfProblemInPrimal`: `while (numberThrownOut && problemStatus_ != 3)`
plus an early `return`), but not the dual.

`ClpSimplexDual::statusOfProblemInDual()` has three singular-basis recovery blocks of
this form:

```cpp
if (internalFactorize(1)) {            // failed: restore the saved basis
  ...
  int returnCode = internalFactorize(1);
  while (returnCode) {                 // "ouch": retry with safer settings
    ...
    returnCode = internalFactorize(2);
  }
}
```

If the deadline passes while one of these blocks runs, every later
`internalFactorize()` returns `-1` at once, and `while (returnCode)` spins forever. Each
pass only reads the clock, which is exactly the `internalFactorize → gettimeofday` at
the top of every backtrace.

Even without the inner loop, the first block ends with `problemStatus_ = -3;`. That
erases the time-limit signal, so `gutsOfDual` goes around again.

This replaces the hypothesis in the earlier draft of this spec, which was that
`hitMaximumIterations()` only reads the clock when `numberIterations_ % 10 == 0`. That
sampling is real, but it is not what loops here. Its only effect is the one in §3.2.

## 3. Changes

### 3.1 `src/Clp/ClpSimplexDual.cpp`: the hang

These changes are the dual counterpart of the primal guard in `f6a2994f`. In each of
the three recovery blocks in `statusOfProblemInDual()`:

- right after the first failed `internalFactorize(1)`: `if (problemStatus_ == 3) return;`;
- the retry loop becomes `while (returnCode && problemStatus_ != 3)`;
- after the retry loop: `if (problemStatus_ == 3) return;`.

When the function returns with `problemStatus_ == 3`, the `if (problemStatus_ >= 0)
break;` in `gutsOfDual` ends the solve as a normal time-limit stop. The early return
skips the basis restoration, the same as the primal guard does: the solve is stopping
anyway, and the caller sees status 3.

### 3.2 `src/Clp/ClpModel.cpp`: a time stop taken for cycling

`OsiClpSolverInterface` has about 12 places that use
`status() == 3 && !hitMaximumIterations()` to mean "Clp stopped because it thought it
was looping". In that case it solves again: first with the other algorithm, then with
dual from an all-slack basis. If those fail too, the last fallback sets the status to
infeasible or optimal ("Real real trouble - treat as infeasible/optimal").

`hitMaximumIterations()` read the clock only when `numberIterations_ % 10 == 0`. So a
stop on the time limit at, say, iteration 1237 answered "not hit", and Osi took it for
cycling.

It now also reads the clock when `problemStatus_ == 3`. Inside the simplex loops the
status is negative, so their every-10-iterations sampling is unchanged.

This part comes from reading the code. It was not observed directly.

### 3.3 Out of scope

- **Why the bases become singular** (numerical trouble). The fix only guarantees that
  the solve exits on time.
- **The other `internalFactorize()` callers.** Only these three dual loops retry
  without a `problemStatus_` check. A `grep -n "while (returnCode)" src/Clp/*.cpp`
  finds nothing else.

## 4. Diff summary

```
 src/Clp/ClpModel.cpp       | 13 +++++++++----
 src/Clp/ClpSimplexDual.cpp | 28 +++++++++++++++++++++++++---
```

## 5. Test plan (to do)

1. **Build.** Do a fresh out-of-tree build of this branch. On Windows/MSYS2 MINGW64, the
   KP benchmark build used:
   `configure --enable-shared --disable-static --without-amd --without-lapack
   --disable-bzlib 'CXXFLAGS=-O2 -DNDEBUG'
   'LDFLAGS=-static-libgcc -static-libstdc++ -Wl,-Bstatic,-lwinpthread,-Bdynamic -Wl,--export-all-symbols'`.
   On Linux, `./configster` or the CI flags work.

2. **`make test`.** Expect 40/40 MIPLIB3 and all C-interface tests to pass. The
   Kernel Pump test is only on the KP branch.

3. **Unit test.** It has not been written. Suggested shape, e.g. a case in
   `test/CbcSolverLpTest.cpp` so that `Makefile.am` needs no change:
   - solve a small LP;
   - call `setMaximumWallSeconds(0)`, `setNumberIterations(7)` and
     `setProblemStatus(3)`;
   - assert that `hitMaximumIterations()` is `true`. Before §3.2 it returns `false`.

   The dual loop itself is hard to trigger deterministically. Cover it with test 4.

4. **Reproduce the hangs under load.** This needs the KP branch merged locally
   (`git merge feature/kernel-pump-heuristic` into a throwaway branch). Use the same
   load as the benchmark: 6 runs in parallel, each wrapped in `timeout <limit+900>`.
   - **Command:** the CLI equivalent of the `iso-kp` config that hung most often:
     ```
     mipster <inst> -randomCbcSeed <s> -sec <limit> -kernelPump on -kernelPumpTime <limit> \
       -feasibilityJump off -feasibilityPump off -roundingHeuristic off -greedyHeuristic off \
       -Rins off -DivingCoefficient off -combineSolutions off -proximitySearch off -Rens off \
       -Vnd off -naiveHeuristics off -DivingSome off -localTreeSearch off -cuts off \
       -maxNodes 0 -solve
     ```
   - **Variants:** also with `-kernelPumpObjective original`, and with the default
     settings plus `-kernelPump on -kernelPumpTime <limit>`.
   - **Instances:** the R-STOP-DP and TTP-PV files are linked from the README of
     https://github.com/assuncao-lucas/kernel-pump.
   - **Cases that hung** (instance, config, seed):

     | Instance | Config | Seeds |
     |---|---|---|
     | circ18abal | `iso-kp`, `iso-kp-orig`, `def-kpT` | 1 |
     | circ18cbal | `iso-kp`, `def-kpT` | 1 |
     | circ18gbal | `iso-kp` | 1 |
     | circ18ibal | `iso-kp-orig` | 1 |
     | circ18enonbal | `iso-kp` | 2, 3 |
     | circ18enonbal | `iso-kp-orig` | 2, 3 |
     | circ18enonbal | `def-kpT` | 2 |
     | circ20abal | `iso-kp-orig` | 3 |
     | circ20bnonbal | `iso-kp-orig` | 2, 3 |
     | circ20dnonbal | `iso-kp-orig` | 1, 2, 3 |
     | circ20ibal | `iso-kp-orig` | 3 |
     | r-stop-dp-C100_3_v2_d0.25_b1 | `iso-kp-orig` | 3 |

     That is all 20 (`iso-kp` = KP alone with `minBinaries`, `iso-kp-orig` = KP alone
     with `original`, `def-kpT` = default + KP with the whole limit as its budget).
   - **Pass criterion:** no run lasts longer than the limit + 30 s. Since the hang only
     shows under load, run the full grid of those instances, not single runs.

5. **No regression** (CONTRIBUTING §5): `scripts/run_experiments.sh --timelimit 300` on
   MIPLIB 2017, `master` vs this branch, on the same machine and with the same
   parallelism.
   - Expected: OVERTIME drops (it was 10/240 on `master`), SOLVED is unchanged or
     higher, and times are statistically the same.
   - Watch INFEASIBLE_WRONG (6/240 on `master`). §3.2 may change it if any of those
     came from the "Real real trouble - treat as infeasible" fallback.

6. **Style.** Run `clang-format` on the two changed files only. Running
   `format-all-sources.sh` rewrites most of the tree with clang-format 23.

## 5b. Second cause: preprocessing time limits compiled out

After §3, MIPLIB 2017 still had 4 OVERTIME and 6 INFEASIBLE_WRONG runs. Their cause
is separate from the dual hang.

- **`CBC_HAS_CLP` is never defined by the autotools build** (`config.h` does not
  have it; only `config_default.h` does). Every time-limit guard behind it was
  compiled out: the LP deadlines in `CglPreProcess` and the remaining-time limit in
  `CbcModel::initialSolve`. Preprocessing LPs and the LP after preprocessing ran
  unbounded.
- **Commits on this branch:**
  - 216c732f: deadline on the LPs of the major-pass loop; when out of time,
    `CbcSolver` skips the case A/B retries and reports "Stopped on time limit"
    instead of "infeasible".
  - 22b57079: the `CglPreProcess` LP deadlines are compiled in every build.
  - d1a40503: the LP after preprocessing is time-limited; a Clp time stop at the
    root (status 1, secondary 9, from the "Real real trouble" fallback) is reported
    as a time stop, not as infeasibility.
- **Still behind `CBC_HAS_CLP`, deliberately left alone:** Gomory/Twomir/MIR2 cuts,
  `tightenBounds`, postprocess and several `CbcModel` blocks. Enabling them changes
  solver behaviour beyond time limits; it is a separate upstream issue.

## 5c. Results (MIPLIB 2017, 300 s, 6 parallel jobs, 239 instances)

`make test`: 59/59 passed.

| Status | master | §3 only | §3 + §5b |
|---|---|---|---|
| SOLVED | 41 | 43 | 43 |
| TIMEOUT | 181 | 185 | 195 |
| OVERTIME | 10 | 4 | 0 |
| INFEASIBLE_WRONG | 6 | 6 | 0 |
| INVALID_SOL | 1 | 1 | 1 |

- Solutions found: 171 → 176. SGM(10) time over all runs: 240.4 s → 222.8 s.
  Over the 41 instances solved by both master and the full branch, 45.7 s → 46.2 s.
- Longest run: 1200 s (killed) → 930 s. The 930 s run is `supportcase7`, which is
  INVALID_SOL at 930 s on master too; it is unrelated to this branch. Six more runs
  end 30–65 s past the limit (dano3_5, ns1644855, rocII-5-11, snp-02-004-104,
  supportcase12, supportcase42), the same as on master.

## 6. Delivery

- Open an issue on h-g-s/mipster with §1–2 and the backtraces, then the PR from
  `assuncao-lucas/mipster:fix/clp-time-limit-check`.
- Mention it in PR #6 (Kernel Pump), whose "Known issue" section points here. That
  section describes the old hypothesis (§2) and counts 19 hung runs instead of 20; correct both.
