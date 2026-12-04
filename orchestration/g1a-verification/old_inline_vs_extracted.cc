#include "x2_rl_deploy_controller/command_composition.h"
#include <cstdio>
#include <map>
#include <random>
#include <string>
#include <vector>

struct OldJoint { std::string name; double position, velocity, effort, stiffness, damping; };
struct OldGroup { std::string name; std::vector<OldJoint> joints; };

// Verbatim transcription of the pre-extraction inline loop in PublishGroupCommands.
std::vector<OldGroup> OldCompose(
    const std::vector<std::string>& group_order,
    const std::vector<std::vector<std::string>>& group_names,
    const std::map<std::string,double>& position, const std::map<std::string,double>& stiffness,
    const std::map<std::string,double>& damping, const std::map<std::string,double>& lpp,
    const std::map<std::string,double>& lps, const std::map<std::string,double>& lpd)
{
  std::vector<OldGroup> out;
  for (size_t g = 0; g < group_order.size(); ++g) {
    OldGroup grp; grp.name = group_order[g];
    for (const auto& name : group_names[g]) {
      const bool owned = position.count(name) != 0;
      if (!owned && !lpp.count(name)) continue;
      OldJoint j;
      j.name = name;
      j.position = owned ? position.at(name) : lpp.at(name);
      j.velocity = 0.0; j.effort = 0.0;
      j.stiffness = owned ? (stiffness.count(name) ? stiffness.at(name) : 0.0)
                          : (lps.count(name) ? lps.at(name) : 0.0);
      j.damping = owned ? (damping.count(name) ? damping.at(name) : 0.0)
                        : (lpd.count(name) ? lpd.at(name) : 0.0);
      grp.joints.push_back(j);
    }
    out.push_back(grp);
  }
  return out;
}

int main() {
  std::mt19937 rng(20261009u);
  std::uniform_real_distribution<double> uni(-5.0, 5.0);
  auto name_of = [](int i){ return std::string("j") + std::to_string(i); };
  const int cases = 3000; int mismatches = 0;
  const std::vector<std::string> group_order = {"arm","head","leg","waist"};
  for (int c = 0; c < cases; ++c) {
    std::map<std::string, std::vector<std::string>> gmap;
    std::vector<std::vector<std::string>> gnames(group_order.size());
    for (size_t g = 0; g < group_order.size(); ++g) {
      if (rng() % 8 == 0) continue;                       // group absent from the source map
      const int n = static_cast<int>(rng() % 5);
      for (int k = 0; k < n; ++k) {
        const std::string nm = name_of(static_cast<int>(rng() % 10));
        bool dup = false; for (const auto& e : gnames[g]) if (e == nm) dup = true;
        if (!dup) gnames[g].push_back(nm);
      }
      gmap[group_order[g]] = gnames[g];
    }
    std::map<std::string,double> position, stiffness, damping, lpp, lps, lpd;
    for (int i = 0; i < 10; ++i) {
      const std::string nm = name_of(i);
      if (rng() % 3 != 0) position[nm] = uni(rng);
      if (rng() % 3 != 0) stiffness[nm] = uni(rng);
      if (rng() % 3 != 0) damping[nm] = uni(rng);
      if (rng() % 2) lpp[nm] = uni(rng);
      if (rng() % 2) lps[nm] = uni(rng);
      if (rng() % 2) lpd[nm] = uni(rng);
    }
    const CommandComposition got = ComposeCommandGroups(gmap, position, stiffness, damping, lpp, lps, lpd);
    const std::vector<OldGroup> want = OldCompose(group_order, gnames, position, stiffness, damping, lpp, lps, lpd);
    bool bad = got.groups.size() != want.size();
    for (size_t g = 0; !bad && g < want.size(); ++g) {
      if (got.groups[g].name != want[g].name || got.groups[g].joints.size() != want[g].joints.size()) { bad = true; break; }
      for (size_t k = 0; k < want[g].joints.size(); ++k) {
        const auto& a = got.groups[g].joints[k]; const auto& b = want[g].joints[k];
        if (a.name != b.name || a.position != b.position || a.velocity != b.velocity || a.effort != b.effort ||
            a.stiffness != b.stiffness || a.damping != b.damping) { bad = true; break; }
      }
    }
    if (bad && ++mismatches <= 3) std::printf("MISMATCH at case %d\n", c);
  }
  std::printf("differential old-inline vs extracted: %d cases, %d mismatches\n", cases, mismatches);
  return mismatches == 0 ? 0 : 1;
}
