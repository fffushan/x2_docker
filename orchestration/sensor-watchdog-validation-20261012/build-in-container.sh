#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
set -u
export AMENT_PREFIX_PATH=/deps/aimdk:${AMENT_PREFIX_PATH:-}
export CMAKE_PREFIX_PATH=/deps/aimdk:/usr/local:${CMAKE_PREFIX_PATH:-}
export LD_LIBRARY_PATH=/deps/aimdk/lib:/usr/local/lib:${LD_LIBRARY_PATH:-}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1
cd /out
printf 'PRIVATE_CONFIGURE_START '; TZ=Asia/Shanghai date '+%Y-%m-%d %H:%M:%S (+08)'
timeout --signal=TERM --kill-after=10s 90s cmake \
  -S /src/x2_controller/x2_rl_deploy_controller -B /out/build \
  -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release -DX2_D5_TEST_SOCKET=/tmp/x2wd-runtime.s
printf 'PRIVATE_COMPILE_START '; TZ=Asia/Shanghai date '+%Y-%m-%d %H:%M:%S (+08)'
# This fresh build compiles the full ROS controller, worker and focused regression targets.
# Direct CMake output keeps the parent monitor alive. No install or controller launch.
timeout --signal=TERM --kill-after=10s 900s cmake --build /out/build --parallel 6 --target \
  x2_rl_deploy_controller x2_diffusion_planner_worker \
  x2_safety_time_tests x2_receive_diagnostics_tests x2_runtime_wiring_tests x2_evidence_event_tests \
  x2_hardware_logic_tests x2_policy_manager_tests x2_hardware_world_state_tests \
  x2_body_kinematics_tests x2_vae_runtime_tests x2_diffusion_runner_tests
printf 'PRIVATE_TEST_START '; TZ=Asia/Shanghai date '+%Y-%m-%d %H:%M:%S (+08)'
timeout --signal=TERM --kill-after=10s 120s ctest --test-dir /out/build \
  --output-on-failure --stop-on-failure --timeout 60 -V \
  -R '^(safety_time_tests|receive_diagnostics_tests|runtime_wiring_tests|evidence_event_tests|hardware_logic_tests|policy_manager_tests|hardware_world_state_tests|body_kinematics_tests|vae_runtime_tests|diffusion_runner_tests)$'
python3 - <<'PY'
from pathlib import Path
import json
log = Path('/out/build/Testing/Temporary/LastTest.log').read_text()
records = [json.loads(line.split('evidence_json: ', 1)[1]) for line in log.splitlines() if 'evidence_json: ' in line]
assert len(records) == 4, len(records)
detail = records[0]['detail']
assert records[0]['event'] == 'receive_diagnostics'
assert len(detail) > 715
assert detail.endswith(' escaped="quote" back\\slash newline\n tab\t control\x01')
for name in ('arm','head','leg','waist','torso_imu','chest_imu','joy'):
    assert name+'[' in detail, name
assert not list(Path('/tmp').glob('x2_evidence_event_tests_*')), 'owned test directory leaked'
print('PARENT_JSON_ROUNDTRIP=PASS records=4 detail_chars='+str(len(detail))+' TEST_CLEANUP=PASS')
PY
file /out/build/x2_rl_deploy_controller /out/build/x2_diffusion_planner_worker
sha256sum /out/build/x2_rl_deploy_controller /out/build/x2_diffusion_planner_worker
printf 'PRIVATE_COMPILE_TEST_RC=0\n'
