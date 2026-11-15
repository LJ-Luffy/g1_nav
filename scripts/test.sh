#!/usr/bin/env bash
set -eo pipefail
G1_TEST_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$G1_TEST_ROOT/scripts/env.sh"
# ROS fixtures publish synthetic TF, obstacles and health states. Keep them
# off the real navigation domain and the wireless discovery profile.
export ROS_DOMAIN_ID=85 ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI="$(/usr/bin/python3 -c 'from g1_nav.simulation.bridge import DDS_URI; print(DDS_URI)')"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
G1_TEST_OUTPUT="$G1_TEST_ROOT/logs/development/$(date +%Y-%m-%d_%H-%M-%S)_离线回归"
mkdir -p "$G1_TEST_OUTPUT"
/usr/bin/python3 -m unittest discover -s "$G1_TEST_ROOT/src/g1_nav/tests" \
  -p 'test_*.py' 2>&1 | tee "$G1_TEST_OUTPUT/python.log"
G1_TEST_BUILD="$(/usr/bin/python3 -m g1_nav.paths build)"
ctest --test-dir "$G1_TEST_BUILD/g1_navigation" --output-on-failure \
  2>&1 | tee "$G1_TEST_OUTPUT/cpp.log"
echo "检查记录：$G1_TEST_OUTPUT"
