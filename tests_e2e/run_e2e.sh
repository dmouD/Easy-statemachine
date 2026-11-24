#!/usr/bin/env bash
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_ROOT="${SCRIPT_DIR}/.build"
RESULTS_ROOT="${SCRIPT_DIR}/.results"

TIER="all"
SCOPE="full"
NO_BUILD=0
DO_CLEAN=0
REPORT_JSON=""

usage() {
  cat <<'EOF'
Usage: tests_e2e/run_e2e.sh [OPTIONS]

Options:
  --tier <1|2|3|4|all>     Tier(s) to run (default: all)
  --scope <full|core-idl>  Test scope (default: full; fails if easy_sm_ros or easy_sm_examples missing)
  --no-build               Skip CMake configure/build steps
  --clean                  Remove tests_e2e/.build and tests_e2e/.results before running
  --report-json <path>     Write machine-readable JSON summary report
  -h, --help               Show this help message and exit 0
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --tier)
      [[ $# -ge 2 ]] || { echo "[ERROR] --tier requires an argument" >&2; exit 2; }
      TIER="$2"
      shift 2
      ;;
    --scope)
      [[ $# -ge 2 ]] || { echo "[ERROR] --scope requires an argument" >&2; exit 2; }
      SCOPE="$2"
      shift 2
      ;;
    --no-build)
      NO_BUILD=1
      shift
      ;;
    --clean)
      DO_CLEAN=1
      shift
      ;;
    --report-json)
      [[ $# -ge 2 ]] || { echo "[ERROR] --report-json requires an argument" >&2; exit 2; }
      REPORT_JSON="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "[ERROR] Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

case "${TIER}" in
  1|2|3|4|all) ;;
  *)
    echo "[ERROR] Invalid --tier '${TIER}'. Expected 1|2|3|4|all." >&2
    exit 2
    ;;
esac

case "${SCOPE}" in
  full|core-idl) ;;
  *)
    echo "[ERROR] Invalid --scope '${SCOPE}'. Expected full|core-idl." >&2
    exit 2
    ;;
esac

if [[ ! -f "/opt/ros/jazzy/setup.bash" ]]; then
  echo "[ERROR] Missing /opt/ros/jazzy/setup.bash" >&2
  exit 1
fi
if [[ ! -f "${WS_ROOT}/install/setup.bash" ]]; then
  echo "[ERROR] Missing ${WS_ROOT}/install/setup.bash (run colcon build first)" >&2
  exit 1
fi

if [[ "${DO_CLEAN}" -eq 1 ]]; then
  rm -rf "${BUILD_ROOT}" "${RESULTS_ROOT}"
fi
mkdir -p "${BUILD_ROOT}" "${RESULTS_ROOT}"

# Clean stale XML artifacts for selected tiers so summary reflects current run only
if [[ "${TIER}" == "all" ]]; then
  rm -f "${RESULTS_ROOT}"/*.xml
else
  rm -f "${RESULTS_ROOT}"/*tier"${TIER}"*.xml
fi

# Step 1: Build core_e2e in a strictly ROS-stripped environment
if [[ "${NO_BUILD}" -eq 0 ]]; then
  echo "=== [BUILD] core_e2e (pure C++14, ROS-stripped) ==="
  (
    set -e
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_VERSION ROS_PACKAGE_PATH
    export CMAKE_PREFIX_PATH="${WS_ROOT}/install/easy_sm_core"
    cmake -S "${SCRIPT_DIR}/core_e2e" -B "${BUILD_ROOT}/core_e2e" -DCMAKE_BUILD_TYPE=RelWithDebInfo && \
      cmake --build "${BUILD_ROOT}/core_e2e" -j"$(nproc)"
  )
  CORE_BUILD_RC=$?
  if [[ "${CORE_BUILD_RC}" -ne 0 ]]; then
    echo "[FAIL] core_e2e build failed (exit ${CORE_BUILD_RC})" >&2
    exit 1
  fi
fi

# Source ROS 2 Jazzy & workspace install for ros_e2e and pytest
# Disable nounset temporarily because ROS setup scripts reference unset variables
set +u
source /opt/ros/jazzy/setup.bash
source "${WS_ROOT}/install/setup.bash"
set -u

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${E2E_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-97}}"
export EASY_SM_WS_ROOT="${WS_ROOT}"
export EASY_SM_CORE_E2E_BIN="${BUILD_ROOT}/core_e2e/core_e2e_tests"
export EASY_SM_ROS_E2E_BUILD="${BUILD_ROOT}/ros_e2e"

if [[ "${NO_BUILD}" -eq 0 ]]; then
  echo "=== [BUILD] ros_e2e (ROS 2 C++17) ==="
  cmake -S "${SCRIPT_DIR}/ros_e2e" -B "${BUILD_ROOT}/ros_e2e" -DCMAKE_BUILD_TYPE=RelWithDebInfo
  ROS_CFG_RC=$?
  if [[ "${ROS_CFG_RC}" -ne 0 ]]; then
    echo "[FAIL] ros_e2e configure failed (exit ${ROS_CFG_RC})" >&2
    exit 1
  fi
  cmake --build "${BUILD_ROOT}/ros_e2e" -j"$(nproc)"
  ROS_BUILD_RC=$?
  if [[ "${ROS_BUILD_RC}" -ne 0 ]]; then
    echo "[FAIL] ros_e2e build failed (exit ${ROS_BUILD_RC})" >&2
    exit 1
  fi
fi

# Verify required test binaries exist (especially under --no-build)
if [[ ! -x "${BUILD_ROOT}/core_e2e/core_e2e_tests" ]]; then
  echo "[FAIL] Missing executable ${BUILD_ROOT}/core_e2e/core_e2e_tests (run without --no-build first)." >&2
  exit 1
fi
if [[ "${TIER}" == "1" || "${TIER}" == "2" || "${TIER}" == "all" ]]; then
  if [[ ! -x "${BUILD_ROOT}/ros_e2e/ros_e2e_f11_tests" ]]; then
    echo "[FAIL] Missing executable ${BUILD_ROOT}/ros_e2e/ros_e2e_f11_tests (run without --no-build first)." >&2
    exit 1
  fi
fi

# Verify scope=full prerequisites
ROS_AVAILABLE=0
if [[ -f "${BUILD_ROOT}/ros_e2e/ros_e2e_status.txt" ]]; then
  # shellcheck disable=SC1090
  source "${BUILD_ROOT}/ros_e2e/ros_e2e_status.txt"
  ROS_AVAILABLE="${EASY_SM_ROS_AVAILABLE:-0}"
fi

if [[ "${SCOPE}" == "full" ]]; then
  if [[ ! -d "${WS_ROOT}/install/easy_sm_ros" ]] || [[ ! -d "${WS_ROOT}/install/easy_sm_examples" ]] || [[ "${ROS_AVAILABLE}" -ne 1 ]] || [[ ! -x "${BUILD_ROOT}/ros_e2e/ros_e2e_tests" ]] || [[ ! -x "${BUILD_ROOT}/ros_e2e/ros_e2e_bridge_host" ]]; then
    echo "[FAIL] --scope full requires easy_sm_ros and easy_sm_examples to be installed and ros_e2e_tests + ros_e2e_bridge_host to be built." >&2
    echo "       Detected: install/easy_sm_ros=$(test -d "${WS_ROOT}/install/easy_sm_ros" && echo yes || echo no), install/easy_sm_examples=$(test -d "${WS_ROOT}/install/easy_sm_examples" && echo yes || echo no), ros_e2e_tests=$(test -x "${BUILD_ROOT}/ros_e2e/ros_e2e_tests" && echo yes || echo no), ros_e2e_bridge_host=$(test -x "${BUILD_ROOT}/ros_e2e/ros_e2e_bridge_host" && echo yes || echo no)" >&2
    echo "       Use '--scope core-idl' to run F1-F11 core+IDL E2E tests before M4/M5 land." >&2
    exit 1
  fi
fi

if [[ "${TIER}" == "all" ]]; then
  TIERS=(1 2 3 4)
else
  TIERS=("${TIER}")
fi

declare -a STEP_NAMES=()
declare -a STEP_TIERS=()
declare -a STEP_RCS=()

record_step() {
  STEP_NAMES+=("$1")
  STEP_TIERS+=("$2")
  STEP_RCS+=("$3")
}

for T in "${TIERS[@]}"; do
  echo ""
  echo "=========================================="
  echo " Running Tier ${T} (scope=${SCOPE})"
  echo "=========================================="

  # 1. Core C++14 GTest harness
  echo "--- [Tier ${T}] core_e2e_tests ---"
  "${BUILD_ROOT}/core_e2e/core_e2e_tests" \
    --gtest_filter="Tier${T}_*" \
    --gtest_output="xml:${RESULTS_ROOT}/core_tier${T}.xml"
  record_step "core_e2e_tier${T}" "${T}" "$?"

  # 2. F11 C++17 IDL tests (Tier 1 and Tier 2)
  if [[ "${T}" == "1" || "${T}" == "2" ]]; then
    echo "--- [Tier ${T}] ros_e2e_f11_tests ---"
    "${BUILD_ROOT}/ros_e2e/ros_e2e_f11_tests" \
      --gtest_filter="Tier${T}_*" \
      --gtest_output="xml:${RESULTS_ROOT}/f11_cpp_tier${T}.xml"
    record_step "f11_cpp_tier${T}" "${T}" "$?"
  fi

  # 3. Full ROS 2 C++17 Adapter/Bridge/Example tests (only in full scope)
  if [[ "${SCOPE}" == "full" ]]; then
    echo "--- [Tier ${T}] ros_e2e_tests ---"
    "${BUILD_ROOT}/ros_e2e/ros_e2e_tests" \
      --gtest_filter="Tier${T}_*" \
      --gtest_output="xml:${RESULTS_ROOT}/ros_cpp_tier${T}.xml"
    record_step "ros_cpp_tier${T}" "${T}" "$?"
  fi

  # 4. Pytest harness (build/IDL/CLI/docs/audit)
  echo "--- [Tier ${T}] pytest ---"
  if [[ "${SCOPE}" == "core-idl" ]]; then
    PY_MARKER="tier${T} and core_idl"
  else
    PY_MARKER="tier${T}"
  fi
  pytest -v -c "${SCRIPT_DIR}/pytest.ini" "${SCRIPT_DIR}" \
    -m "${PY_MARKER}" \
    --junitxml="${RESULTS_ROOT}/pytest_tier${T}.xml"
  record_step "pytest_tier${T}" "${T}" "$?"
done

# Summarize results from JUnit XMLs + step exit codes
SUMMARY_JSON="${RESULTS_ROOT}/summary.json"
python3 - "${RESULTS_ROOT}" "${SUMMARY_JSON}" "${SCOPE}" "${TIER}" "${STEP_NAMES[@]}" -- "${STEP_TIERS[@]}" -- "${STEP_RCS[@]}" <<'PYEOF'
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

args = sys.argv[1:]
results_dir = Path(args[0])
out_json = Path(args[1])
scope = args[2]
tier_opt = args[3]

rest = args[4:]
sep1 = rest.index("--")
names = rest[:sep1]
rest2 = rest[sep1 + 1:]
sep2 = rest2.index("--")
tiers = rest2[:sep2]
rcs = [int(x) for x in rest2[sep2 + 1:]]

steps = [{"step": n, "tier": int(t), "exit_code": rc} for n, t, rc in zip(names, tiers, rcs)]

selected_tiers = {1, 2, 3, 4} if tier_opt == "all" else {int(tier_opt)}

tier_stats = {}
empty_xmls = []
for xml_path in sorted(results_dir.glob("*.xml")):
    stem = xml_path.stem
    try:
        t_num = int(stem.split("tier")[-1])
    except ValueError:
        continue
    if t_num not in selected_tiers:
        continue
    if scope == "core-idl" and stem.startswith("ros_cpp_"):
        continue
    try:
        root = ET.parse(xml_path).getroot()
    except ET.ParseError:
        continue
    st = tier_stats.setdefault(t_num, {"tests": 0, "failures": 0, "errors": 0, "skipped": 0})
    suites = [root] if root.tag == "testsuite" else root.findall(".//testsuite")
    xml_tests = 0
    for s in suites:
        cnt = int(s.attrib.get("tests", 0))
        xml_tests += cnt
        st["tests"] += cnt
        st["failures"] += int(s.attrib.get("failures", 0))
        st["errors"] += int(s.attrib.get("errors", 0))
        st["skipped"] += int(s.attrib.get("skipped", 0))
    if xml_tests == 0:
        empty_xmls.append(xml_path.name)

overall_ok = all(s["exit_code"] == 0 for s in steps) and not empty_xmls
payload = {
    "scope": scope,
    "tier": tier_opt,
    "overall_passed": overall_ok,
    "steps": steps,
    "tier_stats": {str(k): v for k, v in sorted(tier_stats.items())},
}
out_json.write_text(json.dumps(payload, indent=2), encoding="utf-8")

print("\n==================== E2E SUMMARY ====================")
print(f"Scope: {scope} | Tier: {tier_opt}")
print(f"{'Step':<24} {'Tier':<6} {'Exit':<6} {'Status'}")
for s in steps:
    status = "PASS" if s["exit_code"] == 0 else "FAIL"
    print(f"{s['step']:<24} {s['tier']:<6} {s['exit_code']:<6} {status}")
print("-----------------------------------------------------")
total_tests = 0
total_fail = 0
for t_num, st in sorted(tier_stats.items()):
    passed = st["tests"] - st["failures"] - st["errors"] - st["skipped"]
    total_tests += st["tests"]
    total_fail += st["failures"] + st["errors"]
    print(f"Tier {t_num}: total={st['tests']}, passed={passed}, failed={st['failures']}, errors={st['errors']}, skipped={st['skipped']}")
print(f"TOTAL JUnit cases executed: {total_tests} | Failures+Errors: {total_fail}")
print("OVERALL:", "PASS" if overall_ok else "FAIL")
print("=====================================================")
if empty_xmls:
    print("ERROR: Empty JUnit XMLs detected:", empty_xmls)
sys.exit(0 if overall_ok else 1)
PYEOF
SUM_RC=$?

if [[ -n "${REPORT_JSON}" ]]; then
  cp "${SUMMARY_JSON}" "${REPORT_JSON}"
fi

for rc in "${STEP_RCS[@]}"; do
  if [[ "${rc}" -ne 0 ]]; then
    exit 1
  fi
done
exit "${SUM_RC}"
