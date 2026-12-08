#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
py="${PYTHON:-python}"
cxx="${CXX:-g++}"
eigen="${EIGEN_INCLUDE_DIR:-/usr/include/eigen3}"
test -f "$eigen/Eigen/Core"
read -ra pyflags <<< "$("$py" -m pybind11 --includes)"
suffix=$("$py" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
"$cxx" -O3 -UNDEBUG -std=c++17 -shared -fPIC -fvisibility=hidden -DEIGEN_RUNTIME_NO_MALLOC -I"$eigen" "${pyflags[@]}" mekf.cpp -o "gse_native$suffix"
