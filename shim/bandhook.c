/*
 * bandhook.c — LD_PRELOAD shim around vendor MuJoCo 3.3.7.
 *
 * The harness lifecycle is per-trial, not per-process:
 *
 *   hold (initial):   pure vendor passthrough; no mjModel or mjData writes.
 *   release:          the harness tendons' stiffness and damping are zero and
 *                     stay zero for the rest of the trial.
 *   ball_release:     the tennis ball's world weld is cleared.  This is a SECOND, INDEPENDENT
 *                     latch: the band release does not touch the weld, and the ball release
 *                     does not touch the band.  A tennis overlay that stays in "hold" with
 *                     the band released is the point - the ball hangs where it was placed
 *                     until the operator drops it, so a rehearsal can choose the wait.  A
 *                     model with no `ball_hold` equality (every vendor robot) ignores the
 *                     command.
 *   operator reset:   an explicit mj_resetData / mj_resetDataKeyframe call
 *                     *outside* the physics step (i.e. the GUI Reset button)
 *                     restores the original model-defined coefficients, closes
 *                     the ball weld again and starts a new held trial.  A stale
 *                     release command left in the control file from the previous
 *                     trial is suppressed.
 *
 * The hook is never moved. Release changes physics only; the visual hook and
 * tendons remain visible. Commands are read from /tmp/x2_hook_ctrl at ~20 Hz.
 * Only complete newline-terminated lines are accepted, and host writers must
 * replace the file atomically.
 *
 * Release is a property of the simulator *trial*, not of one mjModel object:
 * MuJoCo models can be reloaded or copied at runtime (the vendor module ships
 * sim::mj::ModelManager::LoadModel/Reset and imports mj_loadXML/mj_copyModel),
 * and a fresh model would otherwise bring the harness back at full stiffness.
 * So the model passed to every mj_step is examined, and the zeroing is
 * re-asserted (and logged) if a different model shows up after release.
 *
 * Distinguishing operator reset from internal auto-reset:
 *   mj_step internally calls mj_checkPos / mj_checkVel / mj_checkAcc, which call
 *   mj_resetData through the GOT PLT on the *same* mjData being stepped when NaN
 *   or Inf is detected.  This is a numerical auto-reset, not an operator action;
 *   it must NOT start a new trial or restore coefficients.  A thread-local
 *   in-physics guard (g_in_physics) is set before real_step runs and cleared
 *   after; mj_resetData / mj_resetDataKeyframe wrappers check this guard and
 *   skip the operator-reset path when it is set.
 *
 *   mj_loadXML and mj_makeData also call mj_resetData through the GOT PLT, but
 *   on a freshly allocated mjData (different pointer than the stepped data).
 *   These are also correctly ignored by the in-physics guard (they happen
 *   outside mj_step) and by the stepped-data check.
 *
 *   mj_copyModel does NOT call mj_resetData.  But a copy of a released model
 *   carries zeroed coefficients, and when the shim first sees the copy it
 *   would cache 0/0 as "originals".  To handle this, mj_copyModel is wrapped:
 *   if the source model has cached originals, those originals are propagated
 *   to the copy.
 *
 *   mj_deleteModel and mj_deleteData invalidate stale cache entries and active
 *   pointers so freed memory is never dereferenced.
 *
 * Original coefficient tracking:
 *   Originals are tracked in a dynamic array keyed by mjModel pointer.  There
 *   is no fixed capacity limit and no silent fallback.  When a model is first
 *   seen (via ensure_ids or mj_copyModel), its current tendon stiffness and
 *   damping are recorded.  On operator reset, the recorded originals are
 *   restored.  On mj_deleteModel, the entry is invalidated.
 *
 * Diagnostics: the state file reports the release state of the model that is
 * actually being stepped -- stiffness, band length and band force, pelvis
 * position -- so a run can be audited without watching the GUI.
 * X2_HOOK_TRACE=<path> additionally appends a CSV time series.
 */

#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <mujoco/mujoco.h>

#include "x2_ball_state.h"
#include "x2_diffusion_snapshot.h"

static const char* CTRL_FILE  = "/tmp/x2_hook_ctrl";
static const char* STATE_FILE = "/tmp/x2_hook_state";
static const char* DEBUG_FILE = "/tmp/x2_hook_debug.log";
#define STATE_HZ    20
#define TRACE_HZ    100
#define MAX_CTRL_SZ 4096

enum harness_mode { MODE_HOLD = 0, MODE_RELEASE };

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static enum harness_mode g_mode = MODE_HOLD;
/* The tennis ball's own latch.  Deliberately NOT derived from g_mode: the band and the ball
 * release on separate commands, so a rehearsal can let the robot go and hold the ball, then
 * drop the ball when the operator says so. */
static int g_ball_released = 0;
static int g_debug = 0;

/* Thread-local in-physics guard: set before real_step, cleared after.
 * When set, mj_resetData / mj_resetDataKeyframe wrappers skip the operator-reset
 * path because the call originates from inside mj_step (numerical auto-reset),
 * not from an explicit operator action. */
static __thread int g_in_physics = 0;

/* ids are resolved per mjModel, because the simulator may swap models at runtime */
static const mjModel* g_ids_model = NULL;
static int g_ids_ok = 0;
static int g_tid_left = -1;
static int g_tid_right = -1;
static int g_bid_pelvis = -1;
/* Optional tennis bodies: present only in the tennis overlay, so a vendor model resolves them
 * to -1 and the ball channel simply reports the poses it does have. */
static int g_bid_ball = -1;
static int g_bid_head = -1;
static int g_bid_racket = -1;
/* Optional: the tennis ball's world weld.  Present only in a tennis overlay model, so the shim
 * stays compatible with vendor models that have no such constraint. */
static int g_eq_ball = -1;
static long g_models_seen = 0;

/* Forward declaration for dbg — defined below but needed by orig_record and the snapshot path */
static void dbg(const char* fmt, ...);

/* --- Opt-in read-only diffusion snapshot (X2_DIFFUSION_SNAPSHOT) ---
 *
 * When the environment variable X2_DIFFUSION_SNAPSHOT names a file, the shim publishes a
 * coherent seqlock packet of the model/data that mj_step actually steps.  The packet is the
 * D5 measured-state source (shim/include/x2_diffusion_snapshot.h).  This path only reads the
 * stepped mjModel/mjData: it writes no physics and leaves release/reset behavior unchanged.
 * Off by default; a missing or unusable path disables it without affecting the harness.
 *
 * Link-origin velocities: MuJoCo `cvel` is centered on the root body's subtree center of
 * mass.  mjlab's world state (the behavior oracle) uses the robot root (pelvis) subtree COM
 * as the reference point, so each link-origin velocity is `cvel_lin + omega x (xpos - ref)`.
 * The root quaternion is MuJoCo `xquat` (wxyz) directly.  A reader must not invent values:
 * when any of the 20 contract body names is unresolved the packet advertises body_count 0. */

static const char* const kSnapshotBodyNames[X2_D5_SNAPSHOT_BODY_COUNT] = {
  "pelvis",
  "left_hip_roll_link",
  "left_knee_link",
  "left_ankle_roll_link",
  "right_hip_roll_link",
  "right_knee_link",
  "right_ankle_roll_link",
  "torso_link",
  "left_shoulder_roll_link",
  "left_elbow_link",
  "left_wrist_yaw_link",
  "left_wrist_pitch_link",
  "left_wrist_roll_link",
  "right_shoulder_roll_link",
  "right_elbow_link",
  "right_wrist_yaw_link",
  "right_wrist_pitch_link",
  "right_wrist_roll_link",
  "head_yaw_link",
  "head_pitch_link",
};

static int g_snapshot_enabled = 0;
static X2D5SnapshotPacket* g_snapshot_map = NULL;
static uint64_t g_snapshot_seq = 0;          /* last even sequence value written */
static uint64_t g_sample_id = 0;             /* strictly increasing per published packet */
static uint64_t g_trial_generation = 1;      /* bumped on operator reset / model change */
static const mjModel* g_snapshot_model = NULL;  /* model the packet currently describes */
static uint64_t g_snapshot_model_identity = 0;
static int g_snapshot_bodies_ok = 0;
static int g_snapshot_body_id[X2_D5_SNAPSHOT_BODY_COUNT];

/* --- Original coefficient tracking (lifetime-aware, no fixed capacity) --- */

struct orig_entry { const mjModel* m; double k[2]; double b[2]; };
static struct orig_entry* g_orig_arr = NULL;
static int g_orig_count = 0;
static int g_orig_cap = 0;

/* Store originals for a model pointer. Caller must hold g_lock. */
static void orig_store(const mjModel* m, const double k[2], const double b[2]) {
  int i;
  for (i = 0; i < g_orig_count; ++i) {
    if (g_orig_arr[i].m == m) break;
  }
  if (i == g_orig_count) {
    if (g_orig_count >= g_orig_cap) {
      int new_cap = g_orig_cap == 0 ? 16 : g_orig_cap * 2;
      struct orig_entry* p = realloc(g_orig_arr, new_cap * sizeof(struct orig_entry));
      if (!p) {
        fprintf(stderr, "[bandhook] fatal: cannot preserve original harness coefficients\n");
        abort();
      }
      g_orig_arr = p;
      g_orig_cap = new_cap;
    }
    g_orig_count++;
  }
  g_orig_arr[i] = (struct orig_entry){ .m = m, .k = {k[0], k[1]}, .b = {b[0], b[1]} };
}

/* Record first-seen coefficients without overwriting originals after release.
 * Caller must hold g_lock; ensure_ids has resolved the tendon ids. */
static void orig_record(const mjModel* m) {
  for (int i = 0; i < g_orig_count; ++i) {
    if (g_orig_arr[i].m == m) return;
  }
  const double k[2] = {m->tendon_stiffness[g_tid_left], m->tendon_stiffness[g_tid_right]};
  const double b[2] = {m->tendon_damping[g_tid_left], m->tendon_damping[g_tid_right]};
  orig_store(m, k, b);
}

/* Look up originals for a model pointer.  Returns 1 if found.
 * Caller must hold g_lock. */
static int orig_lookup(const mjModel* m, double k[2], double b[2]) {
  for (int i = 0; i < g_orig_count; ++i) {
    if (g_orig_arr[i].m == m) {
      k[0] = g_orig_arr[i].k[0]; k[1] = g_orig_arr[i].k[1];
      b[0] = g_orig_arr[i].b[0]; b[1] = g_orig_arr[i].b[1];
      return 1;
    }
  }
  return 0;
}

/* Invalidate a cache entry for a model pointer (on mj_deleteModel).
 * Caller must hold g_lock. */
static void orig_invalidate(const mjModel* m) {
  for (int i = 0; i < g_orig_count; ++i) {
    if (g_orig_arr[i].m == m) {
      g_orig_arr[i] = g_orig_arr[--g_orig_count];
      return;
    }
  }
}

/* control-file polling state (file scope so reset can invalidate it) */
static dev_t  g_ctrl_dev = 0;
static ino_t  g_ctrl_ino = 0;
static off_t  g_ctrl_size = -1;
static time_t g_ctrl_mtime = 0;

/* the model/data stepped by the call currently being handled */
static const mjModel* g_step_model = NULL;
static mjData*       g_step_data  = NULL;
static long g_step = 0;
static long g_rezeros = 0;
static int g_trace = 0;
static const char* g_trace_path = NULL;

static void (*real_step)(const mjModel*, mjData*) = NULL;
static void (*real_forward)(const mjModel*, mjData*) = NULL;
static void (*real_reset)(const mjModel*, mjData*) = NULL;
static void (*real_resetkf)(const mjModel*, mjData*, int) = NULL;
static mjModel* (*real_copyModel)(mjModel*, const mjModel*) = NULL;
static void (*real_deleteModel)(mjModel*) = NULL;
static void (*real_deleteData)(mjData*) = NULL;
static pthread_once_t once_real = PTHREAD_ONCE_INIT;

static const char* mode_name(void) {
  return g_mode == MODE_RELEASE ? "release" : "hold";
}

static const char* ball_mode_name(void) {
  return g_ball_released ? "release" : "hold";
}

/* --- Read-only snapshot helpers (all called under g_lock from the step/hook paths) --- */

static int64_t snapshot_now_us(void) {
  struct timespec ts;
  if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
  return (int64_t)ts.tv_sec * 1000000 + (int64_t)(ts.tv_nsec / 1000);
}

static void snapshot_copy_name(char* dst, size_t cap, const char* src) {
  size_t i = 0;
  if (src) {
    while (i + 1 < cap && src[i] != '\0') {
      dst[i] = src[i];
      ++i;
    }
  }
  dst[i] = '\0';
}

/* Seqlock publish: `sequence` is odd while the payload is copied, even when it is stable. */
static void snapshot_seqlock_write(const X2D5SnapshotPacket* packet) {
  if (!g_snapshot_map) return;
  const size_t seq_offset = offsetof(X2D5SnapshotPacket, sequence);
  unsigned char* base = (unsigned char*)g_snapshot_map;
  const uint64_t odd = g_snapshot_seq + 1;
  __atomic_store_n(&g_snapshot_map->sequence, odd, __ATOMIC_RELEASE);
  __atomic_thread_fence(__ATOMIC_SEQ_CST);
  memcpy(base, packet, seq_offset);
  memcpy(base + seq_offset + sizeof(uint64_t),
         (const unsigned char*)packet + seq_offset + sizeof(uint64_t),
         sizeof(X2D5SnapshotPacket) - seq_offset - sizeof(uint64_t));
  __atomic_thread_fence(__ATOMIC_SEQ_CST);
  __atomic_store_n(&g_snapshot_map->sequence, odd + 1, __ATOMIC_RELEASE);
  g_snapshot_seq = odd + 1;
}

/* World-frame link position and link-origin linear velocity of one body. */
static void snapshot_link_state(const mjData* d, int body, int reference,
                                float position[3], float velocity[3]) {
  const double* xpos = d->xpos + 3 * body;
  const double* cvel = d->cvel + 6 * body;
  const double* ref = d->subtree_com + 3 * reference;
  const double offset[3] = { xpos[0] - ref[0], xpos[1] - ref[1], xpos[2] - ref[2] };
  double spin[3];
  mju_cross(spin, cvel, offset);
  for (int k = 0; k < 3; ++k) {
    position[k] = (float)xpos[k];
    velocity[k] = (float)(cvel[3 + k] + spin[k]);
  }
}

static void snapshot_resolve_bodies(const mjModel* m) {
  int ok = 1;
  for (int i = 0; i < (int)X2_D5_SNAPSHOT_BODY_COUNT; ++i) {
    int id = mj_name2id(m, mjOBJ_BODY, kSnapshotBodyNames[i]);
    if (id < 0 || id >= m->nbody) {
      id = -1;
      ok = 0;
    }
    g_snapshot_body_id[i] = id;
  }
  g_snapshot_bodies_ok = ok;
}

static void snapshot_publish(const mjModel* m, const mjData* d) {
  if (!g_snapshot_enabled || !g_snapshot_map || !m || !d) return;

  X2D5SnapshotPacket packet;
  memset(&packet, 0, sizeof(packet));
  packet.magic = X2_D5_SNAPSHOT_MAGIC;
  packet.version = X2_D5_SNAPSHOT_VERSION;
  packet.size = (uint32_t)sizeof(X2D5SnapshotPacket);
  packet.flags = 0;
  packet.capture_time_us = snapshot_now_us();
  packet.trial_generation = g_trial_generation;
  packet.model_identity = g_snapshot_model_identity;
  packet.model_identity_valid = 1;
  snapshot_copy_name(packet.model_name, X2_D5_SNAPSHOT_MODEL_NAME_CAP,
                     mj_id2name(m, mjOBJ_MODEL, 0));
  packet.sim_time_seconds = d->time;
  packet.sim_step = (uint64_t)g_step;
  packet.sample_id = ++g_sample_id;

  if (g_snapshot_bodies_ok) {
    const int root = g_snapshot_body_id[0];
    packet.body_count = X2_D5_SNAPSHOT_BODY_COUNT;
    snapshot_link_state(d, root, root, packet.root_position,
                        packet.root_linear_velocity_world);
    for (int k = 0; k < 4; ++k) {
      packet.root_quaternion_wxyz[k] = (float)d->xquat[4 * root + k];
    }
    for (int k = 0; k < 3; ++k) {
      packet.root_angular_velocity_world[k] = (float)d->cvel[6 * root + k];
    }
    for (int i = 0; i < (int)X2_D5_SNAPSHOT_BODY_COUNT; ++i) {
      snapshot_copy_name(packet.bodies[i].name, X2_D5_SNAPSHOT_BODY_NAME_CAP,
                         kSnapshotBodyNames[i]);
      snapshot_link_state(d, g_snapshot_body_id[i], root,
                          packet.bodies[i].position_world,
                          packet.bodies[i].linear_velocity_world);
    }
  } else {
    packet.body_count = 0;
  }

  snapshot_seqlock_write(&packet);
}

/* Publish an explicitly invalid packet: a reset, a model change or a deletion happened. */
static void snapshot_invalidate(void) {
  if (!g_snapshot_enabled || !g_snapshot_map) return;

  X2D5SnapshotPacket packet;
  memset(&packet, 0, sizeof(packet));
  packet.magic = X2_D5_SNAPSHOT_MAGIC;
  packet.version = X2_D5_SNAPSHOT_VERSION;
  packet.size = (uint32_t)sizeof(X2D5SnapshotPacket);
  packet.flags = X2_D5_SNAPSHOT_FLAG_INVALIDATED;
  packet.capture_time_us = snapshot_now_us();
  packet.trial_generation = g_trial_generation;
  packet.model_identity = g_snapshot_model_identity;
  packet.sample_id = ++g_sample_id;
  packet.body_count = 0;

  snapshot_seqlock_write(&packet);
}

/* Called at the top of every mj_step: bind the stepped model and publish its state. */
static void snapshot_step(const mjModel* m, const mjData* d) {
  if (!g_snapshot_enabled) return;
  if (m != g_snapshot_model) {
    const int rebind = (g_snapshot_model != NULL);
    g_snapshot_model = m;
    g_snapshot_model_identity = m->signature;
    snapshot_resolve_bodies(m);
    if (rebind) {
      g_trial_generation++;
      snapshot_invalidate();  /* the previous packet described another model */
    }
  }
  snapshot_publish(m, d);
}

static void snapshot_open_channel(void) {
  const char* path = getenv("X2_DIFFUSION_SNAPSHOT");
  if (!path || !*path) return;

  const int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
  if (fd < 0) {
    dbg("snapshot disabled: cannot open %s", path);
    return;
  }
  if (ftruncate(fd, (off_t)sizeof(X2D5SnapshotPacket)) != 0) {
    close(fd);
    dbg("snapshot disabled: cannot size %s", path);
    return;
  }
  void* mapping = mmap(NULL, sizeof(X2D5SnapshotPacket), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (mapping == MAP_FAILED) {
    close(fd);
    dbg("snapshot disabled: cannot map %s", path);
    return;
  }
  g_snapshot_map = (X2D5SnapshotPacket*)mapping;
  g_snapshot_enabled = 1;
  close(fd);  /* the mapping keeps the file alive */
  dbg("snapshot enabled: %s", path);
}

static void dbg(const char* fmt, ...) {
  if (!g_debug) return;
  va_list ap;
  va_start(ap, fmt);
  FILE* f = fopen(DEBUG_FILE, "a");
  if (f) {
    time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    fprintf(f, "[%02d:%02d:%02d] ", tm.tm_hour, tm.tm_min, tm.tm_sec);
    vfprintf(f, fmt, ap);
    fputc('\n', f);
    fclose(f);
  }
  va_end(ap);
}

static void resolve_real(void) {
  real_step = (void (*)(const mjModel*, mjData*))dlsym(RTLD_NEXT, "mj_step");
  real_forward = (void (*)(const mjModel*, mjData*))dlsym(RTLD_NEXT, "mj_forward");
  real_reset = (void (*)(const mjModel*, mjData*))dlsym(RTLD_NEXT, "mj_resetData");
  real_resetkf = (void (*)(const mjModel*, mjData*, int))dlsym(RTLD_NEXT, "mj_resetDataKeyframe");
  real_copyModel = (mjModel* (*)(mjModel*, const mjModel*))dlsym(RTLD_NEXT, "mj_copyModel");
  real_deleteModel = (void (*)(mjModel*))dlsym(RTLD_NEXT, "mj_deleteModel");
  real_deleteData = (void (*)(mjData*))dlsym(RTLD_NEXT, "mj_deleteData");
  if (!real_step || !real_forward || !real_reset || !real_resetkf ||
      !real_copyModel || !real_deleteModel || !real_deleteData) {
    fprintf(stderr, "[bandhook] fatal: dlsym(RTLD_NEXT) failed (%s)\n", dlerror());
    abort();
  }
}

/* Bind the harness tendon/pelvis ids to this model. Re-runs when the stepped model
 * changes, so a reloaded or copied model is never silently left unmanaged. */
/* --- Ball state channel (X2_BALL_SNAPSHOT) ---
 *
 * Publishes what the policy's ball input is derived from, from the ONE simulation that runs the
 * robot, the racket and the ball.  A separate publisher process reads this and adds only the
 * delay, noise and dropout of the real estimator; it runs no physics of its own, so the ball it
 * reports cannot disagree with the ball in the scene.
 *
 * Cost per step: one 232-byte copy under a seqlock.  No syscall, no allocation.
 */
static X2BallState* g_ball_map = NULL;
static uint64_t g_ball_seq = 0;

static void ball_channel_open(void) {
  const char* path = getenv("X2_BALL_SNAPSHOT");
  if (!path || !*path) return;
  const int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
  if (fd < 0) {
    dbg("ball channel disabled: cannot open %s", path);
    return;
  }
  if (ftruncate(fd, (off_t)sizeof(X2BallState)) != 0) {
    close(fd);
    dbg("ball channel disabled: cannot size %s", path);
    return;
  }
  void* mapping = mmap(NULL, sizeof(X2BallState), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (mapping == MAP_FAILED) {
    close(fd);
    dbg("ball channel disabled: cannot map %s", path);
    return;
  }
  g_ball_map = (X2BallState*)mapping;
  close(fd); /* the mapping keeps the file alive */
  dbg("ball channel enabled: %s (%zu bytes)", path, sizeof(X2BallState));
}

static void copy_body(const mjModel* m, const mjData* d, int body, double pos[3], double quat[4]) {
  if (body < 0 || body >= m->nbody) return;
  for (int i = 0; i < 3; ++i) pos[i] = d->xpos[3 * body + i];
  for (int i = 0; i < 4; ++i) quat[i] = d->xquat[4 * body + i];
}

static void ball_channel_publish(const mjModel* m, const mjData* d) {
  if (!g_ball_map || !m || !d) return;
  X2BallState packet;
  memset(&packet, 0, sizeof(packet));
  packet.magic = X2_BALL_STATE_MAGIC;
  packet.step = (uint64_t)g_step;
  packet.time = d->time;
  struct timespec ts;
  if (clock_gettime(CLOCK_REALTIME, &ts) == 0) {
    packet.wall_ns = (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
  }
  if (g_bid_ball >= 0 && g_bid_ball < m->nbody) {
    for (int i = 0; i < 3; ++i) packet.ball[i] = d->xpos[3 * g_bid_ball + i];
    packet.valid |= X2_BALL_VALID_BALL;
  }
  if (g_bid_pelvis >= 0 && g_bid_pelvis < m->nbody) {
    copy_body(m, d, g_bid_pelvis, packet.pelvis_pos, packet.pelvis_quat);
    packet.valid |= X2_BALL_VALID_PELVIS;
  }
  if (g_bid_head >= 0 && g_bid_head < m->nbody) {
    copy_body(m, d, g_bid_head, packet.head_pos, packet.head_quat);
    packet.valid |= X2_BALL_VALID_HEAD;
  }
  if (g_bid_racket >= 0 && g_bid_racket < m->nbody) {
    copy_body(m, d, g_bid_racket, packet.racket_pos, packet.racket_quat);
    packet.valid |= X2_BALL_VALID_RACKET;
  }

  const size_t seq_offset = offsetof(X2BallState, sequence);
  unsigned char* base = (unsigned char*)g_ball_map;
  const uint64_t odd = g_ball_seq + 1;
  __atomic_store_n(&g_ball_map->sequence, odd, __ATOMIC_RELEASE);
  __atomic_thread_fence(__ATOMIC_SEQ_CST);
  memcpy(base, &packet, seq_offset);
  memcpy(base + seq_offset + sizeof(uint64_t),
         (const unsigned char*)&packet + seq_offset + sizeof(uint64_t),
         sizeof(X2BallState) - seq_offset - sizeof(uint64_t));
  __atomic_thread_fence(__ATOMIC_SEQ_CST);
  __atomic_store_n(&g_ball_map->sequence, odd + 1, __ATOMIC_RELEASE);
  g_ball_seq = odd + 1;
}

static void ensure_ids(const mjModel* m) {
  if (!m || m == g_ids_model) return;

  g_ids_model = m;
  g_ids_ok = 0;
  g_tid_left = g_tid_right = g_bid_pelvis = -1;
  g_eq_ball = -1;

  if (m->nbody < 1 || m->nbody > 10000 || m->ntendon < 0 || m->ntendon > 100000) {
    dbg("id resolve failed: implausible model dimensions (%p)", (void*)m);
    return;
  }

  g_tid_left = mj_name2id(m, mjOBJ_TENDON, "band_left");
  g_tid_right = mj_name2id(m, mjOBJ_TENDON, "band_right");
  g_bid_pelvis = mj_name2id(m, mjOBJ_BODY, "pelvis");
  g_bid_ball = mj_name2id(m, mjOBJ_BODY, "ball");                    /* optional */
  g_bid_head = mj_name2id(m, mjOBJ_BODY, "head_pitch_link");         /* optional */
  g_bid_racket = mj_name2id(m, mjOBJ_BODY, "tennis_racket");         /* optional */
  g_eq_ball = mj_name2id(m, mjOBJ_EQUALITY, "ball_hold");  /* optional */
  if (g_tid_left < 0 || g_tid_right < 0 ||
      g_tid_left >= m->ntendon || g_tid_right >= m->ntendon ||
      g_bid_pelvis < 0 || g_bid_pelvis >= m->nbody) {
    dbg("id resolve failed: harness tendons or pelvis missing (%p)", (void*)m);
    return;
  }

  g_models_seen++;
  g_ids_ok = 1;
  orig_record(m);
  dbg("ids ok (model #%ld %p): tendons=%d/%d pelvis=%d stiffness=%.1f/%.1f damping=%.1f/%.1f mode=%s",
      g_models_seen, (void*)m, g_tid_left, g_tid_right, g_bid_pelvis,
      m->tendon_stiffness[g_tid_left], m->tendon_stiffness[g_tid_right],
      m->tendon_damping[g_tid_left], m->tendon_damping[g_tid_right], mode_name());
}

/* Zero both stiffness and damping on the stepped model.  Idempotent: if the
 * coefficients are already zero (e.g. a copied model that was already zeroed),
 * nothing happens.  Called under g_lock before the real mj_step. */
static void apply_release(const mjModel* m) {
  if (!g_ids_ok || !m) {
    dbg("release: harness ids unavailable for model %p; not applied", (void*)m);
    return;
  }
  mjModel* writable = (mjModel*)m;
  int      dirty = (writable->tendon_stiffness[g_tid_left] != 0.0 ||
                    writable->tendon_stiffness[g_tid_right] != 0.0 ||
                    writable->tendon_damping[g_tid_left] != 0.0 ||
                    writable->tendon_damping[g_tid_right] != 0.0);
  if (!dirty) return;

  writable->tendon_stiffness[g_tid_left] = 0.0;
  writable->tendon_stiffness[g_tid_right] = 0.0;
  writable->tendon_damping[g_tid_left] = 0.0;
  writable->tendon_damping[g_tid_right] = 0.0;
  g_rezeros++;
  dbg("release applied to model %p at step %ld (re-assert #%ld): tendon stiffness and damping set to zero",
      (void*)m, g_step, g_rezeros);
}

static void handle_command(char* line) {
  while (*line == ' ' || *line == '\t') line++;
  char* end = line + strlen(line);
  while (end > line && (end[-1] == ' ' || end[-1] == '\t' || end[-1] == '\r')) *--end = '\0';

  if (*line == '\0' || *line == '#') return;
  if (strcmp(line, "release") == 0) {
    if (g_mode == MODE_RELEASE) return;
    g_mode = MODE_RELEASE;
    apply_release(g_step_model);
  } else if (strcmp(line, "hold") == 0) {
    if (g_mode == MODE_RELEASE) dbg("cmd: hold ignored; release is latched until operator reset");
  } else if (strcmp(line, "ball_release") == 0) {
    if (g_ball_released) return;
    g_ball_released = 1;
    dbg("cmd: ball_release; the ball's world weld is cleared on the next step");
  } else {
    dbg("cmd: unsupported command ignored: '%s'", line);
  }
}

/* Mark the current control file as already-consumed so that any stale
 * "release" left from the previous trial is never re-processed.  Only a
 * fresh write (different inode/mtime/size) will be read on the next poll.
 * Called under g_lock. */
static void reset_ctrl_tracking(void) {
  struct stat st;
  if (stat(CTRL_FILE, &st) == 0) {
    g_ctrl_dev = st.st_dev;
    g_ctrl_ino = st.st_ino;
    g_ctrl_size = st.st_size;
    g_ctrl_mtime = st.st_mtime;
  } else {
    g_ctrl_dev = 0;
    g_ctrl_ino = 0;
    g_ctrl_size = -1;
    g_ctrl_mtime = 0;
  }
}

static void read_ctrl(void) {
  struct stat st;
  if (stat(CTRL_FILE, &st) != 0) return;

  if (g_ctrl_ino != 0 && st.st_dev == g_ctrl_dev && st.st_ino == g_ctrl_ino &&
      st.st_size == g_ctrl_size && st.st_mtime == g_ctrl_mtime) return;

  g_ctrl_dev = st.st_dev;
  g_ctrl_ino = st.st_ino;
  g_ctrl_size = st.st_size;
  g_ctrl_mtime = st.st_mtime;

  FILE* f = fopen(CTRL_FILE, "r");
  if (!f) return;
  char buf[MAX_CTRL_SZ];
  size_t n = fread(buf, 1, sizeof(buf) - 1, f);
  fclose(f);
  if (n == 0) return;
  buf[n] = '\0';

  char* p = buf;
  while (*p) {
    char* nl = strchr(p, '\n');
    if (!nl) {
      dbg("discarded partial trailing command: '%s'", p);
      break;
    }
    *nl = '\0';
    handle_command(p);
    p = nl + 1;
  }
}

/* Band state of the model being stepped: what the physics actually sees. */
struct band_info {
  int    ok;
  double k[2], b[2];        /* stiffness, damping                                  */
  double len[2], vel[2];    /* tendon length, length rate                          */
  double f[2];              /* spring + damper force actually applied to the robot */
};

static double clampd(double x, double lo, double hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

static void read_band(const mjModel* m, const mjData* d, struct band_info* bi) {
  memset(bi, 0, sizeof(*bi));
  if (!g_ids_ok || !m || !d) return;

  const int tid[2] = { g_tid_left, g_tid_right };
  for (int i = 0; i < 2; ++i) {
    const int t = tid[i];
    bi->k[i]   = m->tendon_stiffness[t];
    bi->b[i]   = m->tendon_damping[t];
    bi->len[i] = d->ten_length[t];
    bi->vel[i] = d->ten_velocity[t];
    /* MuJoCo spring/damper tendon: force = k * (len - clamp(len, springlength[0..1])) + b * lenvel */
    const double rest = clampd(bi->len[i], m->tendon_lengthspring[2 * t], m->tendon_lengthspring[2 * t + 1]);
    bi->f[i] = bi->k[i] * (bi->len[i] - rest) + bi->b[i] * bi->vel[i];
  }
  bi->ok = 1;
}

static void pelvis_pos(const mjData* d, double xyz[3]) {
  xyz[0] = xyz[1] = xyz[2] = -1.0;
  if (g_ids_ok && g_bid_pelvis >= 0 && d) {
    for (int i = 0; i < 3; ++i) xyz[i] = d->xpos[3 * g_bid_pelvis + i];
  }
}

static void write_state(const mjModel* m, const mjData* d) {
  struct band_info bi;
  read_band(m, d, &bi);
  double pelvis[3];
  pelvis_pos(d, pelvis);

  FILE* f = fopen(STATE_FILE, "w");
  if (!f) return;
  fprintf(f,
          "time=%.3f step=%ld mode=%s ready=%d stiffness=%.1f,%.1f damping=%.1f,%.1f pelvis_z=%.3f "
          "model=%p models=%ld len=%.4f,%.4f force=%.2f,%.2f pelvis=%.3f,%.3f,%.3f rezeros=%ld "
          "ball=%s\n",
          d ? d->time : 0.0, g_step, mode_name(), g_ids_ok,
          bi.k[0], bi.k[1], bi.b[0], bi.b[1], pelvis[2],
          (void*)m, g_models_seen, bi.len[0], bi.len[1], bi.f[0], bi.f[1],
          pelvis[0], pelvis[1], pelvis[2], g_rezeros, ball_mode_name());
  fclose(f);
}

static void trace_sample(const mjModel* m, const mjData* d) {
  if (!g_trace || !g_trace_path) return;
  struct band_info bi;
  read_band(m, d, &bi);
  double pelvis[3];
  pelvis_pos(d, pelvis);

  struct stat st;
  const int needs_header = (stat(g_trace_path, &st) != 0) || st.st_size == 0;
  FILE*     f            = fopen(g_trace_path, "a");
  if (!f) return;
  if (needs_header) {
    fprintf(f, "time,step,mode,models,ready,k_left,k_right,b_left,b_right,"
               "len_left,len_right,force_left,force_right,px,py,pz\n");
  }
  fprintf(f, "%.3f,%ld,%s,%ld,%d,%.1f,%.1f,%.1f,%.1f,%.4f,%.4f,%.2f,%.2f,%.3f,%.3f,%.3f\n",
          d ? d->time : 0.0, g_step, mode_name(), g_models_seen, g_ids_ok,
          bi.k[0], bi.k[1], bi.b[0], bi.b[1], bi.len[0], bi.len[1], bi.f[0], bi.f[1],
          pelvis[0], pelvis[1], pelvis[2]);
  fclose(f);
}

static void step_tick(const mjModel* m, mjData* d) {
  g_step++;
  g_step_model = m;
  g_step_data  = d;
  ensure_ids(m);
  if (g_mode == MODE_RELEASE) apply_release(m);

  /* The tennis ball has its OWN latch and is NOT part of the band release.  Keeping the weld
   * closed while the band is released is what holds the ball in the air after a+t; the operator
   * drops it with a separate `ball_release` command.  A model without the weld leaves g_eq_ball
   * at -1 and nothing changes. */
  if (m && d && g_eq_ball >= 0 && g_eq_ball < m->neq) {
    d->eq_active[g_eq_ball] = g_ball_released ? 0 : 1;
  }

  const double ts    = (m && m->opt.timestep > 0.0) ? m->opt.timestep : 0.002;
  const int    every = STATE_HZ > 0 ? (int)(1.0 / (ts * STATE_HZ)) : 50;
  const int    trate = TRACE_HZ > 0 ? (int)(1.0 / (ts * TRACE_HZ)) : 10;
  /* Every step: the ball moves at 1 kHz, so a 20 Hz sample would be up to 50 ms stale before the
   * publisher even adds its own delay. */
  ball_channel_publish(m, d);
  if (g_step % (every < 1 ? 1 : every) == 0) {
    read_ctrl();
    write_state(m, d);
  }
  if (g_trace && g_step % (trate < 1 ? 1 : trate) == 0) trace_sample(m, d);
  snapshot_step(m, d);
}

/* Operator GUI Reset: restore original model-defined coefficients and start a
 * new held trial.  Called from mj_resetData / mj_resetDataKeyframe wrappers.
 *
 * Only fires when the reset is an *explicit operator action*, not a numerical
 * auto-reset from inside mj_step.  The thread-local g_in_physics guard is set
 * before real_step runs and cleared after; when it is set, the reset wrapper
 * skips this path entirely (the call originated from mj_checkPos/mj_checkVel/
 * mj_checkAcc inside mj_step).  The guard is also checked here for safety.
 *
 * Additionally requires d == g_step_data (same mjData as being stepped) to
 * avoid misinterpreting resets on scratch mjData (e.g. from mj_makeData).
 * Both m and d are checked under g_lock to avoid races.
 *
 * The real reset has already run (it only touches mjData, not mjModel), so we
 * restore the model fields here.  Stale control-file content is suppressed so
 * an unread pre-reset "release" cannot fire on the fresh trial. */
static void on_operator_reset(const mjModel* m, mjData* d) {
  if (g_in_physics) return;  /* numerical auto-reset inside mj_step */
  if (!m || !d) return;
  pthread_mutex_lock(&g_lock);
  if (d != g_step_data || m != g_step_model) {
    pthread_mutex_unlock(&g_lock);
    return;  /* reset on a different mjData/mjModel — not an operator reset */
  }
  ensure_ids(m);
  if (g_ids_ok) {
    double ok[2], ob[2];
    if (orig_lookup(m, ok, ob)) {
      mjModel* writable = (mjModel*)m;
      writable->tendon_stiffness[g_tid_left] = ok[0];
      writable->tendon_stiffness[g_tid_right] = ok[1];
      writable->tendon_damping[g_tid_left] = ob[0];
      writable->tendon_damping[g_tid_right] = ob[1];
      dbg("operator reset: restored coefficients k=%.1f,%.1f b=%.1f,%.1f on model %p",
          ok[0], ok[1], ob[0], ob[1], (void*)m);
    } else {
      dbg("operator reset: no cached originals for model %p; coefficients unchanged", (void*)m);
    }
  } else {
    dbg("operator reset: no harness tendons on model %p; mode set to hold", (void*)m);
  }
  g_mode = MODE_HOLD;
  g_ball_released = 0;
  reset_ctrl_tracking();
  if (g_snapshot_enabled) {
    g_trial_generation++;
    snapshot_invalidate();
  }
  dbg("operator reset: mode=hold ball=hold, trial started, stale ctrl suppressed");
  pthread_mutex_unlock(&g_lock);
}

void mj_step(const mjModel* m, mjData* d) {
  pthread_once(&once_real, resolve_real);
  pthread_mutex_lock(&g_lock);
  if (m && d) step_tick(m, d);
  pthread_mutex_unlock(&g_lock);
  /* A depth counter preserves the guard through nested MuJoCo calls. */
  g_in_physics++;
  real_step(m, d);
  g_in_physics--;
}

void mj_forward(const mjModel* m, mjData* d) {
  pthread_once(&once_real, resolve_real);
  g_in_physics++;
  real_forward(m, d);
  g_in_physics--;
}

void mj_resetData(const mjModel* m, mjData* d) {
  pthread_once(&once_real, resolve_real);
  real_reset(m, d);
  on_operator_reset(m, d);
}

void mj_resetDataKeyframe(const mjModel* m, mjData* d, int kf) {
  pthread_once(&once_real, resolve_real);
  real_resetkf(m, d, kf);
  on_operator_reset(m, d);
}

/* A copy inherits the source's originals, not its released coefficients.
 * An existing destination may have unrelated cached originals and tendon ids. */
mjModel* mj_copyModel(mjModel* dest, const mjModel* src) {
  pthread_once(&once_real, resolve_real);
  double sk[2], sb[2];
  pthread_mutex_lock(&g_lock);
  const int source_cached = orig_lookup(src, sk, sb);
  pthread_mutex_unlock(&g_lock);

  /* Do not hold g_lock across MuJoCo: it may call other interposed functions. */
  mjModel* result = real_copyModel(dest, src);
  if (result) {
    pthread_mutex_lock(&g_lock);
    orig_invalidate(result);
    if (g_ids_model == result) {
      g_ids_model = NULL;
      g_ids_ok = 0;
      g_tid_left = g_tid_right = g_bid_pelvis = -1;
    }
    if (source_cached) {
      orig_store(result, sk, sb);
      dbg("mj_copyModel: propagated originals from %p to %p", (void*)src, (void*)result);
    }
    /* For an unbound source, the next ensure_ids records the copied values.
     * Never retain the old destination's originals or resolved ids. */
    pthread_mutex_unlock(&g_lock);
  }
  return result;
}

void mj_deleteModel(mjModel* m) {
  pthread_once(&once_real, resolve_real);
  pthread_mutex_lock(&g_lock);
  orig_invalidate(m);
  if (g_ids_model == m) {
    g_ids_model = NULL;
    g_ids_ok = 0;
    g_tid_left = g_tid_right = g_bid_pelvis = -1;
  }
  if (g_step_model == m) {
    g_step_model = NULL;
    g_step_data = NULL;
  }
  if (g_snapshot_enabled && g_snapshot_model == m) {
    g_trial_generation++;
    snapshot_invalidate();
    g_snapshot_model = NULL;
    g_snapshot_bodies_ok = 0;
  }
  pthread_mutex_unlock(&g_lock);
  real_deleteModel(m);
}

void mj_deleteData(mjData* d) {
  pthread_once(&once_real, resolve_real);
  pthread_mutex_lock(&g_lock);
  if (g_step_data == d) {
    g_step_data = NULL;
    g_step_model = NULL;
    if (g_snapshot_enabled) {
      g_trial_generation++;
      snapshot_invalidate();
      g_snapshot_model = NULL;
      g_snapshot_bodies_ok = 0;
    }
  }
  pthread_mutex_unlock(&g_lock);
  real_deleteData(d);
}

__attribute__((constructor))
static void bandhook_init(void) {
  g_debug = getenv("X2_HOOK_DEBUG") != NULL;
  const char* ec = getenv("X2_HOOK_CTRL");
  if (ec && *ec) CTRL_FILE = ec;
  const char* es = getenv("X2_HOOK_STATE");
  if (es && *es) STATE_FILE = es;
  const char* ed = getenv("X2_HOOK_DEBUG_FILE");
  if (ed && *ed) DEBUG_FILE = ed;
  const char* trace = getenv("X2_HOOK_TRACE");
  if (trace && *trace) {
    g_trace = 1;
    g_trace_path = trace;
    dbg("trace enabled: %s", trace);
  }
  snapshot_open_channel();
  ball_channel_open();
  dbg("shim initialized: mode=hold, reset-to-hang, ctrl=%s, state=%s", CTRL_FILE, STATE_FILE);
}
