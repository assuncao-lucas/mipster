/* Kernel Pump heuristic tests (-kernelPump).

   Part A — the heuristic alone.  Every other primal heuristic and every cut
   generator is switched off and the search stops at the root (max nodes 0),
   so a solution can only come from the Kernel Pump (or from an integral root
   LP, which the control run detects).  Run once per kernel objective
   (original, minBinaries, maxBinaries); each run must produce at least one
   solution and every pool solution must pass validate_all_saved_solutions.
   The control run, with the Kernel Pump off, must find nothing; if it does,
   the instance cannot isolate the heuristic and that is reported, not
   failed.

   Part B — default search with the Kernel Pump on.  The heuristic must not
   break correctness: every pool solution is validated and, when the solver
   claims optimality, the objective must match the certified optimum.

   Instances cover pure binary problems (GAP, set covering, set packing,
   maximum independent set) and mixed binary/continuous ones (fixed-charge
   network flow).  Optima are the certified values used by the
   corresponding test suites, at model level (the set packing and MIS files
   store their maximisation objective negated).

   Fixtures in fixtures/*.mps.gz. */

#include "Cbc_C_Interface.h"
#include "mip_diag.h"
#include "test_utils.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
  const char *name;
  double      expected_obj;
  int         max_nodes;   /* part B node budget (primary stop) */
  int         timeout_sec; /* wall-clock fallback */
} KpTestCase;

static const KpTestCase kp_test_cases[] = {
  {"gap_4a35t_sd42_tight_anticorr_uniform", 1270.0,     50000, 60},
  {"gap_5a20t_sd42_tight_uniform_uniform",   458.0,      5000, 60},
  {"scp_e30_s50_sd42_uniform",                41.0,     10000, 60},
  /* maximisation problems: the MPS files store the negated objective */
  {"spp_e30_s50_sd42_random",               -652.0,     10000, 60},
  {"mis_n15_sd42_random_uniform",           -361.0,     10000, 60},
  {"fcnf_grid_5x5_fixedheavy",               286.61,    50000, 60},
  {"fcnf_random_n20_d4_tight",               658.59,    50000, 60},
};

static const int NUM_TESTS = sizeof(kp_test_cases) / sizeof(kp_test_cases[0]);

static const char *kp_objectives[] = {"original", "minBinaries", "maxBinaries"};
static const int NUM_OBJECTIVES = 3;

/* Primal heuristics that are on by default, switched off in part A. */
static const char *default_heuristics[] = {
  "feasibilityJump", "feasibilityPump", "roundingHeuristic", "greedyHeuristic",
  "Rins", "DivingCoefficient", "combineSolutions", "proximitySearch", "Rens",
  "Vnd", "naiveHeuristics", "DivingSome", "localTreeSearch"};
static const int NUM_DEFAULT_HEURISTICS =
    sizeof(default_heuristics) / sizeof(default_heuristics[0]);

static Cbc_Model *load(const char *fixture_dir, const KpTestCase *tc)
{
  char path[512];
  snprintf(path, sizeof(path), "%s/%s.mps.gz", fixture_dir, tc->name);
  Cbc_Model *m = Cbc_newModel();
  Cbc_setLogLevel(m, 0);
  if (Cbc_readMps(m, path) != 0) {
    printf("    FAIL: cannot read %s\n", path);
    Cbc_deleteModel(m);
    return NULL;
  }
  return m;
}

/* Part A: root only, no cuts, no other heuristic.  kp_objective NULL means
   the Kernel Pump is off (control run).  Returns the number of saved
   solutions, or -1 on a validation failure or read error. */
static int run_isolated(const char *fixture_dir, const KpTestCase *tc,
                        const char *kp_objective)
{
  Cbc_Model *m = load(fixture_dir, tc);
  if (!m)
    return -1;
  for (int i = 0; i < NUM_DEFAULT_HEURISTICS; i++)
    Cbc_setParameter(m, default_heuristics[i], "off");
  Cbc_setParameter(m, "cuts", "off");
  if (kp_objective) {
    Cbc_setParameter(m, "kernelPump", "on");
    Cbc_setParameter(m, "kernelPumpObjective", kp_objective);
    Cbc_setParameter(m, "kernelPumpTime", "30");
  } else {
    Cbc_setParameter(m, "kernelPump", "off");
  }
  Cbc_setMaximumNodes(m, 0);
  Cbc_setMaximumSeconds(m, tc->timeout_sec);
  Cbc_solve(m);

  int nSol = Cbc_numberSavedSolutions(m);
  if (nSol > 0) {
    double tol = mip_obj_tol(m, tc->expected_obj, 1e-4);
    if (validate_all_saved_solutions(m, tc->expected_obj, tol, tc->name) != 0)
      nSol = -1;
  }
  Cbc_deleteModel(m);
  return nSol;
}

static int test_isolated(const char *fixture_dir, const KpTestCase *tc)
{
  int pass = 1;
  int control = run_isolated(fixture_dir, tc, NULL);
  if (control < 0) {
    printf("    FAIL [control]: invalid solution\n");
    pass = 0;
  } else if (control > 0) {
    printf("    note [control]: found %d solution(s) without the Kernel Pump "
           "(integral root LP?); part A cannot isolate the heuristic here\n",
           control);
  }
  for (int k = 0; k < NUM_OBJECTIVES; k++) {
    int nSol = run_isolated(fixture_dir, tc, kp_objectives[k]);
    if (nSol < 0) {
      printf("    FAIL [kernelPumpObjective=%s]: invalid solution\n", kp_objectives[k]);
      pass = 0;
    } else if (nSol == 0) {
      printf("    FAIL [kernelPumpObjective=%s]: no solution\n", kp_objectives[k]);
      pass = 0;
    } else {
      printf("    ok   [kernelPumpObjective=%s]: %d solution(s) validated\n",
             kp_objectives[k], nSol);
    }
  }
  return pass;
}

/* Part B: default search with the Kernel Pump on. */
static int test_full(const char *fixture_dir, const KpTestCase *tc,
                     MipPerfRecord *perf)
{
  char path[512];
  snprintf(path, sizeof(path), "%s/%s.mps.gz", fixture_dir, tc->name);

  perf->name       = tc->name;
  perf->pass       = 0;
  perf->is_optimal = 0;
  perf->nodes      = 0;
  perf->wall_time  = 0.0;
  perf->obj        = 1e30;

  Cbc_Model *m = load(fixture_dir, tc);
  if (!m)
    return 0;
  Cbc_setParameter(m, "kernelPump", "on");
  Cbc_setMaximumNodes(m, tc->max_nodes);
  Cbc_setMaximumSeconds(m, tc->timeout_sec);

  double t0 = perf_wall_time();
  Cbc_solve(m);
  perf->wall_time  = perf_wall_time() - t0;
  perf->is_optimal = Cbc_isProvenOptimal(m);
  perf->nodes      = Cbc_getNodeCount(m);

  int pass = 1;
  int nSol = Cbc_numberSavedSolutions(m);
  if (nSol == 0) {
    printf("    FAIL [full]: no feasible solution found (status=%d)\n", Cbc_status(m));
    Cbc_deleteModel(m);
    return 0;
  }

  double obj = Cbc_getObjValue(m);
  perf->obj = obj;
  double tol = mip_obj_tol(m, tc->expected_obj, 1e-4);
  if (validate_all_saved_solutions(m, tc->expected_obj, tol, tc->name) != 0)
    pass = 0;

  if (perf->is_optimal && fabs(obj - tc->expected_obj) > tol) {
    printf("    FAIL [full]: proven optimal but obj=%.4f != expected=%.4f (tol=%.4f)\n",
           obj, tc->expected_obj, tol);
    pass = 0;

    char tmp_sol[512];
    snprintf(tmp_sol, sizeof(tmp_sol), "/tmp/mipster_diag_kp_%s.sol", tc->name);
    mip_diag_write_sol(m, tmp_sol);
    mip_diag_wrong_optimal(build_mps_model, (void *)path, tc->expected_obj, 300);
    mip_diag_debug_cuts(build_mps_model, (void *)path, tc->expected_obj, 300,
                        tmp_sol, NULL, NULL);
  }

  if (pass)
    printf("    ok   [full]: obj=%.4f  nodes=%ld  time=%.3fs  (%s)\n", obj,
           perf->nodes, perf->wall_time,
           perf->is_optimal ? "proven optimal" : "feasible, not proven optimal");

  Cbc_deleteModel(m);
  perf->pass = pass;
  return pass;
}

int main(int argc, char **argv)
{
  if (argc < 2) {
    fprintf(stderr, "Usage: %s <fixture-dir>\n", argv[0]);
    return 1;
  }

  const char *fixture_dir = argv[1];

  printf("=== Kernel Pump Heuristic Tests ===\n");
  int passed = 0, failed = 0;
  MipPerfRecord perf_records[NUM_TESTS];

  for (int i = 0; i < NUM_TESTS; i++) {
    const KpTestCase *tc = &kp_test_cases[i];
    printf("  %s (expected=%.4f)\n", tc->name, tc->expected_obj);
    int ok = test_isolated(fixture_dir, tc);
    ok = test_full(fixture_dir, tc, &perf_records[i]) && ok;
    perf_records[i].pass = ok;
    if (ok)
      passed++;
    else
      failed++;
  }

  print_perf_summary(perf_records, NUM_TESTS, "Kernel Pump (full search)");
  printf("\n");
  if (failed == 0)
    printf("=== All %d tests PASSED ===\n", passed);
  else
    printf("=== %d passed, %d FAILED ===\n", passed, failed);

  return failed > 0 ? 1 : 0;
}
