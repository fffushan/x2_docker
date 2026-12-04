/*
 * diffusion_snapshot_selftest.c — verifies the opt-in read-only D5 snapshot path of
 * bandhook.c against the vendor's own libmujoco and the x2_suspended scene.
 *
 * The shim publishes shim/include/x2_diffusion_snapshot.h packets when
 * X2_DIFFUSION_SNAPSHOT names a file.  This test drives the same headless model the
 * simulator loads, then checks:
 *
 *   1. the packet is well formed, coherent (even seqlock sequence) and in contract order;
 *   2. every root/body link-origin world position and linear velocity equals an independent
 *      Jacobian oracle (mj_jacBody @ qvel), which proves the COM-to-link-origin conversion
 *      and the world-frame angular velocity convention;
 *   3. the root quaternion is the model's wxyz xquat;
 *   4. an operator reset (mj_resetData) invalidates the packet and advances the trial
 *      generation, and the next step publishes a fresh valid packet with the new generation;
 *   5. a model switch and a model deletion advance the trial generation and re-bind the
 *      packet to the stepped model.
 *
 * It writes no fixture into a shared location: run it through shim/diffusion_snapshot_selftest.sh,
 * which builds a private .so, a private control/state/debug set and a private snapshot file.
 *
 * Physics is not modified: this path only reads mjModel/mjData, so the harness coefficients
 * must still match the model-defined values at the end.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>

#include <mujoco/mujoco.h>

#include "x2_diffusion_snapshot.h"

static int failures = 0;
static int checks = 0;

static void check(int cond, const char* what) {
  checks++;
  printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
  if (!cond) failures++;
}

static const char* const kBodyNames[X2_D5_SNAPSHOT_BODY_COUNT] = {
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

static int read_packet(const char* path, X2D5SnapshotPacket* packet) {
  const int fd = open(path, O_RDONLY);
  if (fd < 0) return 0;
  const ssize_t n = pread(fd, packet, sizeof(*packet), 0);
  close(fd);
  return n == (ssize_t)sizeof(*packet);
}

static int packet_ready(const X2D5SnapshotPacket* p) {
  return p->magic == X2_D5_SNAPSHOT_MAGIC &&
         p->version == X2_D5_SNAPSHOT_VERSION &&
         p->size == (uint32_t)sizeof(X2D5SnapshotPacket) &&
         p->body_count == X2_D5_SNAPSHOT_BODY_COUNT &&
         (p->sequence & 1u) == 0u &&
         p->model_identity_valid == 1 &&
         (p->flags & X2_D5_SNAPSHOT_FLAG_INVALIDATED) == 0u;
}

static int names_in_order(const X2D5SnapshotPacket* p) {
  for (int i = 0; i < (int)X2_D5_SNAPSHOT_BODY_COUNT; ++i) {
    if (strncmp(p->bodies[i].name, kBodyNames[i], X2_D5_SNAPSHOT_BODY_NAME_CAP) != 0) return 0;
  }
  return 1;
}

/* World-frame link-origin velocity oracle: the body-frame Jacobian times qvel. */
static void jacobian_link(const mjModel* m, const mjData* d, int body, double* jacp, double* jacr,
                          double position[3], double velocity[3], double angular[3]) {
  mj_jacBody(m, d, jacp, jacr, body);
  for (int k = 0; k < 3; ++k) {
    position[k] = d->xpos[3 * body + k];
    velocity[k] = 0.0;
    angular[k] = 0.0;
  }
  for (int c = 0; c < m->nv; ++c) {
    for (int k = 0; k < 3; ++k) {
      velocity[k] += jacp[k * m->nv + c] * d->qvel[c];
      angular[k] += jacr[k * m->nv + c] * d->qvel[c];
    }
  }
}

int main(int argc, char** argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: %s <scene.xml>\n", argv[0]);
    return 2;
  }
  const char* snapshot_path = getenv("X2_DIFFUSION_SNAPSHOT");
  if (!snapshot_path || !*snapshot_path) {
    fprintf(stderr, "error: X2_DIFFUSION_SNAPSHOT must name the private snapshot file\n");
    return 2;
  }
  if (!getenv("LD_PRELOAD")) {
    fprintf(stderr, "error: run under LD_PRELOAD=shim/libbandhook.so (see the .sh harness)\n");
    return 2;
  }

  char err[2048] = "";
  mjModel* m = mj_loadXML(argv[1], NULL, err, sizeof(err));
  if (!m) {
    fprintf(stderr, "mj_loadXML failed: %s\n", err);
    return 2;
  }
  mjData* d = mj_makeData(m);

  int body_id[X2_D5_SNAPSHOT_BODY_COUNT];
  for (int i = 0; i < (int)X2_D5_SNAPSHOT_BODY_COUNT; ++i) {
    body_id[i] = mj_name2id(m, mjOBJ_BODY, kBodyNames[i]);
    if (body_id[i] < 0) {
      fprintf(stderr, "error: %s has no body '%s'\n", argv[1], kBodyNames[i]);
      return 2;
    }
  }
  const int root = body_id[0];
  const int band_left = mj_name2id(m, mjOBJ_TENDON, "band_left");
  const double band_k = m->tendon_stiffness[band_left];

  printf("1) settle and publish a coherent packet\n");
  mj_forward(m, d);
  for (int i = 0; i < 50; ++i) mj_step(m, d);

  X2D5SnapshotPacket packet;
  if (!read_packet(snapshot_path, &packet)) {
    fprintf(stderr, "error: could not read %s\n", snapshot_path);
    return 2;
  }
  check(packet_ready(&packet), "packet is well formed and coherent");
  check(names_in_order(&packet), "20 contract body names present in frozen order");
  check(packet.model_identity == m->signature, "packet carries the stepped model signature");

  printf("2) link-origin world frame against a Jacobian oracle\n");
  double* jacp = (double*)malloc(sizeof(double) * 3 * (size_t)m->nv);
  double* jacr = (double*)malloc(sizeof(double) * 3 * (size_t)m->nv);
  double oracle_pos[X2_D5_SNAPSHOT_BODY_COUNT][3];
  double oracle_vel[X2_D5_SNAPSHOT_BODY_COUNT][3];
  double root_pos[3], root_vel[3], root_ang[3];
  if (!jacp || !jacr) {
    fprintf(stderr, "error: allocation failed\n");
    return 2;
  }
  /* The shim publishes at the top of mj_step, so mj_forward makes the current derived state
   * exactly the state the next step will publish. */
  mj_forward(m, d);
  double angular_scratch[3];
  for (int i = 0; i < (int)X2_D5_SNAPSHOT_BODY_COUNT; ++i) {
    jacobian_link(m, d, body_id[i], jacp, jacr, oracle_pos[i], oracle_vel[i], angular_scratch);
  }
  jacobian_link(m, d, root, jacp, jacr, root_pos, root_vel, root_ang);
  const double quat[4] = { d->xquat[4 * root + 0], d->xquat[4 * root + 1],
                           d->xquat[4 * root + 2], d->xquat[4 * root + 3] };
  const double time_before = d->time;
  const uint64_t sample_before = packet.sample_id;

  mj_step(m, d);
  if (!read_packet(snapshot_path, &packet)) {
    fprintf(stderr, "error: could not read %s after step\n", snapshot_path);
    return 2;
  }
  check(packet_ready(&packet), "post-step packet is ready");
  check(packet.sample_id > sample_before, "sample id strictly increased");
  check(fabs(packet.sim_time_seconds - time_before) < 1e-9,
        "packet sim time equals the stepped data time");
  check(fabs(packet.root_position[0] - root_pos[0]) < 1e-4 &&
            fabs(packet.root_position[1] - root_pos[1]) < 1e-4 &&
            fabs(packet.root_position[2] - root_pos[2]) < 1e-4,
        "root position matches the oracle");
  check(fabs(packet.root_quaternion_wxyz[0] - quat[0]) < 1e-6 &&
            fabs(packet.root_quaternion_wxyz[1] - quat[1]) < 1e-6 &&
            fabs(packet.root_quaternion_wxyz[2] - quat[2]) < 1e-6 &&
            fabs(packet.root_quaternion_wxyz[3] - quat[3]) < 1e-6,
        "root quaternion is the model wxyz xquat");
  check(fabs(packet.root_linear_velocity_world[0] - root_vel[0]) < 1e-4 &&
            fabs(packet.root_linear_velocity_world[1] - root_vel[1]) < 1e-4 &&
            fabs(packet.root_linear_velocity_world[2] - root_vel[2]) < 1e-4,
        "root link-origin linear velocity matches the oracle");
  check(fabs(packet.root_angular_velocity_world[0] - root_ang[0]) < 1e-4 &&
            fabs(packet.root_angular_velocity_world[1] - root_ang[1]) < 1e-4 &&
            fabs(packet.root_angular_velocity_world[2] - root_ang[2]) < 1e-4,
        "root world angular velocity matches the oracle");

  int bodies_ok = 1;
  for (int i = 0; i < (int)X2_D5_SNAPSHOT_BODY_COUNT; ++i) {
    for (int k = 0; k < 3; ++k) {
      if (fabs(packet.bodies[i].position_world[k] - oracle_pos[i][k]) > 1e-4) bodies_ok = 0;
      if (fabs(packet.bodies[i].linear_velocity_world[k] - oracle_vel[i][k]) > 1e-4) bodies_ok = 0;
    }
  }
  check(bodies_ok, "all 20 body link-origin positions and velocities match the oracle");

  printf("3) operator reset invalidates the packet and advances the trial\n");
  mj_step(m, d);
  read_packet(snapshot_path, &packet);
  const uint64_t generation_before_reset = packet.trial_generation;
  mj_resetData(m, d);
  read_packet(snapshot_path, &packet);
  check((packet.flags & X2_D5_SNAPSHOT_FLAG_INVALIDATED) != 0u,
        "operator reset marks the packet invalidated");
  check(packet.trial_generation == generation_before_reset + 1,
        "operator reset advances the trial generation");
  check(packet.body_count == 0, "invalidated packet advertises no body state");
  mj_step(m, d);
  read_packet(snapshot_path, &packet);
  check(packet_ready(&packet), "next step publishes a fresh valid packet");
  check(packet.trial_generation == generation_before_reset + 1,
        "fresh packet keeps the new trial generation");
  const uint64_t generation_after_reset = packet.trial_generation;

  printf("4) model switch re-binds the packet and advances the trial\n");
  char err2[2048] = "";
  mjModel* m2 = mj_loadXML(argv[1], NULL, err2, sizeof(err2));
  if (!m2) {
    fprintf(stderr, "second mj_loadXML failed: %s\n", err2);
    return 2;
  }
  mjData* d2 = mj_makeData(m2);
  mj_step(m2, d2);
  read_packet(snapshot_path, &packet);
  check(packet_ready(&packet), "packet valid while a second model is stepped");
  check(packet.model_identity == m2->signature, "packet follows the stepped model signature");
  const uint64_t generation_on_m2 = packet.trial_generation;
  mj_step(m, d);
  read_packet(snapshot_path, &packet);
  check(packet_ready(&packet), "packet valid after switching back to the first model");
  check(packet.model_identity == m->signature, "packet follows the original model signature");
  check(packet.trial_generation > generation_on_m2,
        "model switch advances the trial generation");
  check(packet.trial_generation >= generation_after_reset + 1,
        "model switch did not reuse an old trial generation");

  printf("5) model deletion invalidates the packet\n");
  mj_step(m2, d2);
  read_packet(snapshot_path, &packet);
  if (!packet_ready(&packet)) {
    fprintf(stderr, "error: packet not valid after binding the second model\n");
    return 2;
  }
  const uint64_t generation_before_delete = packet.trial_generation;
  mj_deleteData(d2);
  mj_deleteModel(m2);
  read_packet(snapshot_path, &packet);
  check((packet.flags & X2_D5_SNAPSHOT_FLAG_INVALIDATED) != 0u,
        "deleting the stepped model marks the packet invalidated");
  check(packet.trial_generation == generation_before_delete + 1,
        "deletion advances the trial generation");
  mj_step(m, d);
  read_packet(snapshot_path, &packet);
  check(packet_ready(&packet), "packet recovers after deletion");
  check(packet.model_identity == m->signature, "recovered packet follows the stepped model");

  printf("6) the snapshot path did not modify physics\n");
  check(m->tendon_stiffness[band_left] == band_k,
        "harness stiffness unchanged (snapshot wrote no physics)");

  free(jacp);
  free(jacr);
  mj_deleteData(d);
  mj_deleteModel(m);
  printf("%s (%d checks, %d failure%s)\n",
         failures == 0 ? "SNAPSHOT SELFTEST PASSED" : "SNAPSHOT SELFTEST FAILED",
         checks, failures, failures == 1 ? "" : "s");
  return failures == 0 ? 0 : 1;
}
