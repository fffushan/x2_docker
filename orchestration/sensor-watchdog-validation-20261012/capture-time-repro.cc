#include <cstdio>
#include "x2_rl_deploy_controller/receive_diagnostics.h"
int main() {
  using namespace x2_rl_deploy_controller;
  ReceiveDiagnostics d;
  auto t=d.OnCallbackEntry(ReceiveTopic::kTorsoImu,1000);
  d.OnUpdateCommitted(t,true,5000,1002);
  // The control tick samples now before a concurrent callback commits.
  auto s=d.Capture(1001,5001);
  auto &p=s.topics[ReceiveTopicIndex(ReceiveTopic::kTorsoImu)];
  std::printf("completed=%lld receipt_age_us=%lld snapshot_now=%lld completion_time=%lld\n",p.completion_count,p.receipt_age_us,s.now_mono_us,p.last_completion_mono_us);
  return 0;
}
