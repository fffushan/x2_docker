/* Dump model facts for a MuJoCo scene so it can be diffed against the training model. */
#include <stdio.h>
#include <string.h>
#include <mujoco/mujoco.h>
int main(int argc, char** argv) {
  if (argc < 2) { fprintf(stderr, "usage: %s scene.xml\n", argv[0]); return 2; }
  char err[1024] = "";
  mjModel* m = mj_loadXML(argv[1], NULL, err, sizeof(err));
  if (!m) { fprintf(stderr, "load failed: %s\n", err); return 2; }
  double total = 0.0;
  for (int b = 0; b < m->nbody; ++b) total += m->body_mass[b];
  printf("timestep=%.6f  nbody=%d nq=%d nv=%d nu=%d ntendon=%d  total_mass=%.4f kg\n",
         m->opt.timestep, m->nbody, m->nq, m->nv, m->nu, m->ntendon, total);
  printf("\n-- bodies (mass, inertia diag)\n");
  for (int b = 0; b < m->nbody; ++b) {
    const char* n = mj_id2name(m, mjOBJ_BODY, b);
    printf("  %-22s m=%8.4f  I=%.5f %.5f %.5f\n", n ? n : "(unnamed)", m->body_mass[b],
           m->body_inertia[3*b], m->body_inertia[3*b+1], m->body_inertia[3*b+2]);
  }
  printf("\n-- joints (range, armature, frictionloss, damping)\n");
  for (int j = 0; j < m->njnt; ++j) {
    if (m->jnt_type[j] == mjJNT_FREE) continue;
    const char* n = mj_id2name(m, mjOBJ_JOINT, j);
    const int   d = m->jnt_dofadr[j];
    printf("  %-28s range=[%7.3f %7.3f] armature=%.6f frictionloss=%.3f damping=%.3f\n", n ? n : "?",
           m->jnt_range[2*j], m->jnt_range[2*j+1], m->dof_armature[d], m->dof_frictionloss[d], m->dof_damping[d]);
  }
  printf("\n-- actuators (gain/bias/dyn type, gainprm0, biasprm1/2, ctrlrange, forcerange)\n");
  for (int a = 0; a < m->nu; ++a) {
    const char* n = mj_id2name(m, mjOBJ_ACTUATOR, a);
    printf("  %-34s gain=%d bias=%d dyn=%d gainprm0=%.4f bias1=%.4f bias2=%.4f ctrl=[%.2f %.2f] forcerange=[%.2f %.2f]\n",
           n ? n : "?", m->actuator_gaintype[a], m->actuator_biastype[a], m->actuator_dyntype[a],
           m->actuator_gainprm[10 * a], m->actuator_biasprm[10 * a + 1], m->actuator_biasprm[10 * a + 2],
           m->actuator_ctrlrange[2 * a], m->actuator_ctrlrange[2 * a + 1],
           m->actuator_forcerange[2 * a], m->actuator_forcerange[2 * a + 1]);
  }
  printf("\n-- geoms: friction/condim/priority (feet + floor + non-foot sample)\n");
  for (int g = 0; g < m->ngeom; ++g) {
    const char* n = mj_id2name(m, mjOBJ_GEOM, g);
    if (!n) continue;
    if (strstr(n, "floor") || strstr(n, "foot1") || strstr(n, "knee") || strstr(n, "pelvis"))
      printf("  %-28s friction=[%.3f %.4f %.5f] condim=%d prio=%d contype=%d conaff=%d\n", n,
             m->geom_friction[3*g], m->geom_friction[3*g+1], m->geom_friction[3*g+2],
             m->geom_condim[g], m->geom_priority[g], m->geom_contype[g], m->geom_conaffinity[g]);
  }
  return 0;
}
