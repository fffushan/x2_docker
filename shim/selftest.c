/*
 * selftest.c — verifies the bandhook release-and-reset contract against the
 * vendor's own libmujoco and the same scene the simulator loads.  Headless:
 * no GUI, no controller, no ROS.
 *
 * Covers load-bearing hold, zero-force release, model reload/copy handling,
 * explicit reset-to-hang, stale-command suppression and repeated trials.
 * Regression cases distinguish numerical/scratch resets from operator reset,
 * grow the live-model cache, retire deleted models, exercise keyframe reset,
 * and restore model-authored asymmetric coefficients after copying.
 * Commands use X2_HOOK_CTRL (default: /tmp/x2_hook_ctrl), with the same atomic
 * newline-terminated protocol as release_harness.sh.
 *
 * Run through shim/selftest.sh (it sets LD_PRELOAD).
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>

#include <mujoco/mujoco.h>

static int failures = 0;
static int checks = 0;

static void check(int cond, const char* what) {
  checks++;
  printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
  if (!cond) failures++;
}

/* Same formula the shim reports: MuJoCo spring/damper tendon force. */
static double band_force(const mjModel* m, const mjData* d, int t) {
  const double k   = m->tendon_stiffness[t];
  const double b   = m->tendon_damping[t];
  const double len = d->ten_length[t];
  const double vel = d->ten_velocity[t];
  const double lo  = m->tendon_lengthspring[2 * t];
  const double hi  = m->tendon_lengthspring[2 * t + 1];
  const double rest = len < lo ? lo : (len > hi ? hi : len);
  return k * (len - rest) + b * vel;
}

static void report(const mjModel* m, const mjData* d, const char* tag) {
  const int tl = mj_name2id(m, mjOBJ_TENDON, "band_left");
  const int tr = mj_name2id(m, mjOBJ_TENDON, "band_right");
  const int bp = mj_name2id(m, mjOBJ_BODY, "pelvis");
  printf("  %-22s t=%6.3fs k=%7.1f,%7.1f N/m  F=%+8.2f,%+8.2f N  len=%.4f,%.4f  pelvis_z=%.4f\n",
         tag, d->time, m->tendon_stiffness[tl], m->tendon_stiffness[tr],
         band_force(m, d, tl), band_force(m, d, tr), d->ten_length[tl], d->ten_length[tr],
         bp >= 0 ? d->xpos[3 * bp + 2] : -1.0);
}

/* Exactly what release_harness.sh writes: a complete newline-terminated line,
 * put in place atomically.  Uses X2_HOOK_CTRL env to find the control file path
 * (defaults to /tmp/x2_hook_ctrl for production use). */
static const char* ctrl_path(void) {
  const char* p = getenv("X2_HOOK_CTRL");
  return (p && *p) ? p : "/tmp/x2_hook_ctrl";
}

static void tell_shim(const char* cmd) {
  const char* path = ctrl_path();
  /* mkstemp needs a template ending in XXXXXX */
  char tmp[256];
  snprintf(tmp, sizeof(tmp), "%s.XXXXXX", path);
  int  fd    = mkstemp(tmp);
  if (fd < 0) { perror("mkstemp"); exit(2); }
  char buf[64];
  int len = snprintf(buf, sizeof(buf), "%s\n", cmd);
  if (write(fd, buf, len) != len) { perror("write"); exit(2); }
  close(fd);
  if (rename(tmp, path) != 0) { perror("rename"); exit(2); }
}

static void tell_shim_release(void) { tell_shim("release"); }

int main(int argc, char** argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: %s <scene.xml>\n", argv[0]);
    return 2;
  }
  if (!getenv("LD_PRELOAD")) {
    fprintf(stderr, "error: run this under LD_PRELOAD=shim/libbandhook.so (see shim/selftest.sh)\n");
    return 2;
  }

  char     err[1024] = "";
  mjModel* m         = mj_loadXML(argv[1], NULL, err, sizeof(err));
  if (!m) {
    fprintf(stderr, "mj_loadXML failed: %s\n", err);
    return 2;
  }
  mjData* d = mj_makeData(m);

  const int tl = mj_name2id(m, mjOBJ_TENDON, "band_left");
  const int tr = mj_name2id(m, mjOBJ_TENDON, "band_right");
  const int bp = mj_name2id(m, mjOBJ_BODY, "pelvis");
  if (tl < 0 || tr < 0 || bp < 0) {
    fprintf(stderr, "error: %s has no band_left/band_right tendons or pelvis body\n", argv[1]);
    return 2;
  }

  mj_forward(m, d);
  printf("1) hold (shim mode=hold, must be pure passthrough with the harness live)\n");
  for (int i = 0; i < 2000; ++i) {
    mj_step(m, d);
    if (i % 500 == 0) report(m, d, "hold");
  }
  report(m, d, "hold end (2 s)");

  const double k_hold_l = m->tendon_stiffness[tl];
  const double k_hold_r = m->tendon_stiffness[tr];
  const double b_hold_l = m->tendon_damping[tl];
  const double b_hold_r = m->tendon_damping[tr];
  const double f_hold = fabs(band_force(m, d, tl)) + fabs(band_force(m, d, tr));
  const double z_hold = d->xpos[3 * bp + 2];

  printf("2) release through /tmp/x2_hook_ctrl\n");
  tell_shim_release();

  /* The shim reads the control file on a 20 Hz poll, so the release lands on the first
   * poll after the file appears. Measure that latency instead of assuming one step. */
  int steps_to_release = -1;
  for (int i = 0; i < 500; ++i) { /* up to 0.5 s */
    mj_step(m, d);
    if (m->tendon_stiffness[tl] == 0.0) {
      steps_to_release = i + 1;
      break;
    }
  }
  report(m, d, "release");
  const double latency_ms =
      steps_to_release > 0 ? steps_to_release * m->opt.timestep * 1000.0 : -1.0;
  printf("  release observed after %.0f ms (%d steps at %.0f Hz polling)\n", latency_ms,
         steps_to_release, 1.0 / (m->opt.timestep * 50.0));

  check(k_hold_l > 0.0 && k_hold_r > 0.0, "harness was live while holding (both tendons)");
  check(f_hold > 1.0, "bands carried load while holding");
  check(steps_to_release > 0, "release command was observed");
  check(latency_ms >= 0.0 && latency_ms <= 60.0, "release observed within one 20 Hz poll");
  check(m->tendon_stiffness[tl] == 0.0 && m->tendon_stiffness[tr] == 0.0,
        "stiffness zeroed on the stepped model");
  check(m->tendon_damping[tl] == 0.0 && m->tendon_damping[tr] == 0.0,
        "damping zeroed on the stepped model");
  check(band_force(m, d, tl) == 0.0 && band_force(m, d, tr) == 0.0,
        "band force exactly zero after release");

  printf("3) descent\n");
  for (int i = 0; i < 4000; ++i) mj_step(m, d);
  report(m, d, "4 s after release");
  const double z_after = d->xpos[3 * bp + 2];
  printf("  pelvis_z %.4f -> %.4f (drop %.4f m)\n", z_hold, z_after, z_hold - z_after);
  check(z_after < z_hold - 0.05, "robot is no longer suspended");

  printf("4) models appearing after the release (runtime reload / copy)\n");
  char      err2[1024] = "";
  mjModel*  m2         = mj_loadXML(argv[1], NULL, err2, sizeof(err2));
  if (!m2) {
    fprintf(stderr, "second mj_loadXML failed: %s\n", err2);
    return 2;
  }
  mjData* d2   = mj_makeData(m2);
  const int tl2 = mj_name2id(m2, mjOBJ_TENDON, "band_left");
  printf("  fresh model before step: k=%.1f,%.1f\n", m2->tendon_stiffness[tl2],
         m2->tendon_stiffness[mj_name2id(m2, mjOBJ_TENDON, "band_right")]);
  mj_step(m2, d2);
  printf("  fresh model after step:  k=%.1f,%.1f\n", m2->tendon_stiffness[tl2],
         m2->tendon_stiffness[mj_name2id(m2, mjOBJ_TENDON, "band_right")]);
  check(m2->tendon_stiffness[tl2] == 0.0 &&
            m2->tendon_stiffness[mj_name2id(m2, mjOBJ_TENDON, "band_right")] == 0.0,
        "release re-asserted on a model loaded after release");

  m->tendon_stiffness[tl] = 2000.0;
  m->tendon_stiffness[tr] = 2000.0;
  mj_step(m, d);
  check(m->tendon_stiffness[tl] == 0.0 && m->tendon_stiffness[tr] == 0.0,
        "release re-asserted on a model dirtied after release");

  /* ---- Reset-to-hang tests ---- */

  printf("5) operator reset (mj_resetData restores coefficients and starts new trial)\n");
  /* The model coefficients are currently zero (released).  mj_resetData must
   * restore the original model-defined coefficients and set mode=hold. */
  mj_resetData(m, d);
  mj_forward(m, d);
  report(m, d, "after mj_resetData");
  check(m->tendon_stiffness[tl] == k_hold_l && m->tendon_stiffness[tr] == k_hold_r,
        "stiffness restored to exact original model-defined values after reset (asymmetric)");
  check(m->tendon_damping[tl] == b_hold_l && m->tendon_damping[tr] == b_hold_r,
        "damping restored to exact original model-defined values after reset (asymmetric)");

  /* Step a few times: the harness should hold (mode=hold, no re-zeroing). */
  for (int i = 0; i < 500; ++i) mj_step(m, d);
  report(m, d, "hold after reset (0.5 s)");
  check(m->tendon_stiffness[tl] == k_hold_l && m->tendon_stiffness[tr] == k_hold_r,
        "stiffness remains at original values while holding after reset");
  check(fabs(band_force(m, d, tl)) > 1.0 || fabs(band_force(m, d, tr)) > 1.0,
        "bands carry load again after reset");

  printf("6) stale release suppression (pre-reset release must not fire)\n");
  /* Simulate: controller wrote 'release' before Ctrl+C, but the shim never
   * polled it.  Then mj_resetData starts a new trial.  The stale 'release'
   * must NOT release the new trial. */
  tell_shim_release();  /* write release, but do NOT step (do not let the shim poll) */
  mj_resetData(m, d);
  mj_forward(m, d);
  /* Step enough for the 20 Hz poll to run: the stale release must be suppressed. */
  for (int i = 0; i < 500; ++i) mj_step(m, d);
  report(m, d, "after reset + stale release");
  check(m->tendon_stiffness[tl] == k_hold_l && m->tendon_stiffness[tr] == k_hold_r,
        "stale pre-reset release did NOT release the fresh trial");

  printf("7) fresh post-reset release (new trial can be released again)\n");
  /* A fresh 'release' command written AFTER the reset must release the new trial. */
  tell_shim_release();
  int steps_to_rerelease = -1;
  for (int i = 0; i < 500; ++i) {
    mj_step(m, d);
    if (m->tendon_stiffness[tl] == 0.0) {
      steps_to_rerelease = i + 1;
      break;
    }
  }
  report(m, d, "after fresh post-reset release");
  check(steps_to_rerelease > 0, "fresh post-reset release was observed");
  check(m->tendon_stiffness[tl] == 0.0 && m->tendon_stiffness[tr] == 0.0,
        "stiffness zeroed again after fresh post-reset release");
  check(m->tendon_damping[tl] == 0.0 && m->tendon_damping[tr] == 0.0,
        "damping zeroed again after fresh post-reset release");

  printf("8) hold command after release is ignored (within a trial)\n");
  /* The trial is now released.  An arbitrary 'hold' must not restore the bands. */
  tell_shim("hold");
  for (int i = 0; i < 500; ++i) mj_step(m, d);
  report(m, d, "after hold cmd (ignored)");
  check(m->tendon_stiffness[tl] == 0.0 && m->tendon_stiffness[tr] == 0.0,
        "hold command after release did NOT restore the bands");

  printf("9) repeated reset/release cycle\n");
  /* Second reset: coefficients restored again. */
  mj_resetData(m, d);
  mj_forward(m, d);
  check(m->tendon_stiffness[tl] == k_hold_l && m->tendon_stiffness[tr] == k_hold_r,
        "second reset restores coefficients again");
  /* Step to confirm hold. */
  for (int i = 0; i < 200; ++i) mj_step(m, d);
  check(m->tendon_stiffness[tl] == k_hold_l, "second reset holds");
  /* Second release. */
  tell_shim_release();
  for (int i = 0; i < 500; ++i) {
    mj_step(m, d);
    if (m->tendon_stiffness[tl] == 0.0) break;
  }
  check(m->tendon_stiffness[tl] == 0.0 && m->tendon_stiffness[tr] == 0.0,
        "second release after second reset zeros coefficients");

  /* ---- Parent-proven regression tests ---- */

  printf("10) NaN-triggered auto-reset within mj_step preserves release\n");
  /* A NaN in qpos triggers mj_checkPos -> mj_resetData inside mj_step.
   * The in-physics guard must prevent this from restoring coefficients. */
  mj_resetData(m, d);
  mj_forward(m, d);
  tell_shim_release();
  for (int i = 0; i < 500; ++i) { mj_step(m, d); if (m->tendon_stiffness[tl] == 0.0) break; }
  check(m->tendon_stiffness[tl] == 0.0 && m->tendon_stiffness[tr] == 0.0,
        "released before NaN step");
  d->qpos[0] = NAN;
  for (int i = 0; i < 10; ++i) mj_step(m, d);
  check(m->tendon_stiffness[tl] == 0.0 && m->tendon_stiffness[tr] == 0.0,
        "NaN auto-reset did NOT restore coefficients (release preserved)");

  printf("11) explicit reset after auto-reset restores coefficients\n");
  mj_resetData(m, d);
  mj_forward(m, d);
  check(m->tendon_stiffness[tl] == k_hold_l && m->tendon_stiffness[tr] == k_hold_r,
        "explicit reset after NaN auto-reset restores coefficients");

  printf("12) copy of released model: reset restores propagated originals\n");
  tell_shim_release();
  for (int i = 0; i < 500; ++i) { mj_step(m, d); if (m->tendon_stiffness[tl] == 0.0) break; }
  check(m->tendon_stiffness[tl] == 0.0, "model released before copy");
  mjModel* mc = mj_copyModel(NULL, m);
  mjData* dc = mj_makeData(mc);
  mj_step(mc, dc);  /* ensure_ids + apply_release on the copy */
  check(mc->tendon_stiffness[mj_name2id(mc, mjOBJ_TENDON, "band_left")] == 0.0,
        "copy of released model is zeroed on step");
  mj_resetData(mc, dc);  /* operator reset on the copy */
  check(mc->tendon_stiffness[mj_name2id(mc, mjOBJ_TENDON, "band_left")] == k_hold_l &&
        mc->tendon_stiffness[mj_name2id(mc, mjOBJ_TENDON, "band_right")] == k_hold_r,
        "reset on copy of released model restores propagated originals");
  mj_deleteData(dc);
  mj_deleteModel(mc);

  printf("13) more than 8 live models: cache grows dynamically\n");
  /* Keep all models alive so this exercises capacity growth, not slot reuse.
   * Twenty copies also exceed the dynamic cache's initial capacity of 16. */
  enum { MANY_MODELS = 20 };
  mjModel* many_m[MANY_MODELS];
  mjData* many_d[MANY_MODELS];
  int all_ok = 1;
  for (int i = 0; i < MANY_MODELS; ++i) {
    mjModel* mi = many_m[i] = mj_copyModel(NULL, m2);
    mjData* di = many_d[i] = mj_makeData(mi);
    const int li = mj_name2id(mi, mjOBJ_TENDON, "band_left");
    const int ri = mj_name2id(mi, mjOBJ_TENDON, "band_right");
    mj_step(mi, di);
    mj_resetData(mi, di);
    tell_shim_release();
    for (int j = 0; j < 100; ++j) mj_step(mi, di);
    if (mi->tendon_stiffness[li] != 0.0 || mi->tendon_stiffness[ri] != 0.0 ||
        mi->tendon_damping[li] != 0.0 || mi->tendon_damping[ri] != 0.0) all_ok = 0;
    mj_resetData(mi, di);
    if (mi->tendon_stiffness[li] != k_hold_l || mi->tendon_stiffness[ri] != k_hold_r ||
        mi->tendon_damping[li] != b_hold_l || mi->tendon_damping[ri] != b_hold_r) all_ok = 0;
  }
  check(all_ok, "all 20 live models released and restored exact coefficients");
  for (int i = 0; i < MANY_MODELS; ++i) {
    mj_deleteData(many_d[i]);
    mj_deleteModel(many_m[i]);
  }

  printf("14) deletion and reallocation: freed pointers not reused\n");
  /* Delete m, create a new model, step and release, then reset. */
  /* First ensure m is released and restored. */
  mj_resetData(m, d);
  mj_forward(m, d);
  /* Now delete m/d and create fresh ones. */
  mj_deleteData(d);
  mj_deleteModel(m);
  char err4[1024] = "";
  m = mj_loadXML(argv[1], NULL, err4, sizeof(err4));
  if (!m) { fprintf(stderr, "reload failed: %s\n", err4); return 2; }
  d = mj_makeData(m);
  mj_step(m, d);
  check(m->tendon_stiffness[tl] == k_hold_l,
        "fresh model after delete+reload has original coefficients");
  tell_shim_release();
  for (int i = 0; i < 500; ++i) { mj_step(m, d); if (m->tendon_stiffness[tl] == 0.0) break; }
  check(m->tendon_stiffness[tl] == 0.0, "fresh model released after delete+reload");
  mj_resetData(m, d);
  check(m->tendon_stiffness[tl] == k_hold_l && m->tendon_stiffness[tr] == k_hold_r,
        "reset on model after delete+reload restores coefficients");

  printf("15) scratch mjData reset is ignored while released\n");
  tell_shim_release();
  for (int i = 0; i < 100; ++i) mj_step(m, d);
  mjData* scratch = mj_makeData(m);
  mj_resetData(m, scratch);
  mj_step(m, d);
  check(m->tendon_stiffness[tl] == 0.0 && m->tendon_stiffness[tr] == 0.0 &&
        m->tendon_damping[tl] == 0.0 && m->tendon_damping[tr] == 0.0,
        "scratch allocation/reset did NOT re-enable released bands");
  mj_deleteData(scratch);

  printf("16) mj_resetDataKeyframe wrapper\n");
  /* The x2 model has no keyframes, so resetDataKeyframe is equivalent to resetData. */
  tell_shim_release();
  for (int i = 0; i < 500; ++i) { mj_step(m, d); if (m->tendon_stiffness[tl] == 0.0) break; }
  check(m->tendon_stiffness[tl] == 0.0, "model released before keyframe reset");
  mj_resetDataKeyframe(m, d, 0);
  mj_forward(m, d);
  check(m->tendon_stiffness[tl] == k_hold_l && m->tendon_stiffness[tr] == k_hold_r,
        "mj_resetDataKeyframe restores coefficients");

  printf("17) copy over cached destination: exact asymmetric model-defined restoration\n");
  /* Author unequal coefficients BEFORE compilation: the compiler itself may
   * call mj_step, so mutating a loaded model would be too late to define its
   * original coefficients. No vendor XML files are changed. */
  mjSpec* spec = mj_parseXML(argv[1], NULL, err, sizeof(err));
  if (!spec) { fprintf(stderr, "asymmetric spec load failed: %s\n", err); return 2; }
  const double ak[2] = {k_hold_l * 0.75, k_hold_r * 1.2};
  const double ab[2] = {b_hold_l * 0.65, b_hold_r * 1.35};
  mjsTendon* spec_left = mjs_asTendon(mjs_findElement(spec, mjOBJ_TENDON, "band_left"));
  mjsTendon* spec_right = mjs_asTendon(mjs_findElement(spec, mjOBJ_TENDON, "band_right"));
  if (!spec_left || !spec_right) { fprintf(stderr, "spec harness tendons missing\n"); return 2; }
  spec_left->stiffness = ak[0];
  spec_right->stiffness = ak[1];
  spec_left->damping = ab[0];
  spec_right->damping = ab[1];
  mjModel* asymmetric = mj_compile(spec, NULL);
  if (!asymmetric) { fprintf(stderr, "asymmetric model compile failed\n"); return 2; }
  mj_deleteSpec(spec);
  mj_copyModel(m, asymmetric);
  mj_deleteModel(asymmetric);
  mj_step(m, d);
  tell_shim_release();
  for (int i = 0; i < 100; ++i) mj_step(m, d);
  check(m->tendon_stiffness[tl] == 0.0 && m->tendon_stiffness[tr] == 0.0 &&
        m->tendon_damping[tl] == 0.0 && m->tendon_damping[tr] == 0.0,
        "asymmetric copied model released before reset");
  mj_resetData(m, d);
  check(m->tendon_stiffness[tl] == ak[0] && m->tendon_stiffness[tr] == ak[1],
        "left/right stiffness restored to source's unequal model-defined originals");
  check(m->tendon_damping[tl] == ab[0] && m->tendon_damping[tr] == ab[1],
        "left/right damping restored to source's unequal model-defined originals");

  printf("18) tennis ball weld: released by its own command, not by the band\n");
  /* The ball's world weld used to ride the harness release, so a+t dropped the ball.  It now has
   * its own latch: the band release must leave it closed, `ball_release` must clear it, and an
   * operator reset must close it again for the next trial.  The section is skipped on a model
   * without the weld, which is every vendor robot scene. */
  {
    char     errb[1024] = "";
    mjModel* mb         = mj_loadXML(argv[1], NULL, errb, sizeof(errb));
    if (!mb) { fprintf(stderr, "ball scene load failed: %s\n", errb); return 2; }
    mjData*   db   = mj_makeData(mb);
    const int eq   = mj_name2id(mb, mjOBJ_EQUALITY, "ball_hold");
    const int tlb  = mj_name2id(mb, mjOBJ_TENDON, "band_left");
    if (eq < 0) {
      printf("  skipped: this model has no ball_hold equality (pass the tennis overlay scene)\n");
    } else {
      mj_step(mb, db);
      check(db->eq_active[eq] == 1, "ball weld is closed while the shim holds");

      tell_shim_release(); /* band only - the pre-split coupling would clear the weld here */
      for (int i = 0; i < 500; ++i) {
        mj_step(mb, db);
        if (tlb >= 0 && mb->tendon_stiffness[tlb] == 0.0) break;
      }
      check(tlb >= 0 && mb->tendon_stiffness[tlb] == 0.0, "band released on the ball model");
      check(db->eq_active[eq] == 1, "band release alone leaves the ball weld CLOSED");

      tell_shim("ball_release");
      int steps_to_ball = -1;
      for (int i = 0; i < 500; ++i) {
        mj_step(mb, db);
        if (db->eq_active[eq] == 0) { steps_to_ball = i + 1; break; }
      }
      check(steps_to_ball > 0, "ball_release command was observed");
      check(db->eq_active[eq] == 0, "ball_release clears the weld");
      check(tlb >= 0 && mb->tendon_stiffness[tlb] == 0.0,
            "ball_release does not restore the bands");

      mj_resetData(mb, db);
      mj_forward(mb, db);
      mj_step(mb, db);
      check(db->eq_active[eq] == 1, "operator reset closes the ball weld for the next trial");
      check(tlb < 0 || mb->tendon_stiffness[tlb] != 0.0,
            "operator reset also restores the bands on the ball model");
    }
    mj_deleteData(db);
    mj_deleteModel(mb);
  }

  mj_deleteData(d);
  mj_deleteModel(m);
  mj_deleteData(d2);
  mj_deleteModel(m2);
  printf("%s (%d checks, %d failure%s)\n", failures == 0 ? "SELFTEST PASSED" : "SELFTEST FAILED",
         checks, failures, failures == 1 ? "" : "s");
  return failures == 0 ? 0 : 1;
}
