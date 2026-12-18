#!/usr/bin/env bash
# One target entrypoint. No package installation, service changes or real driver.
set -uo pipefail
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
out=${M1_OUTPUT:-"$workspace/debug_output/linux-$(date -u +%Y%m%dT%H%M%SZ)-$$"}
# Refuse old evidence before creating files or installing the report EXIT trap.
if [[ -L $out || ( -e $out && ! -d $out ) ]]; then
  printf 'M1_OUTPUT must be a new or empty directory: %s\n' "$out" >&2; exit 2
fi
if [[ -d $out ]]; then
  shopt -s nullglob dotglob
  evidence_entries=("$out"/*)
  shopt -u nullglob dotglob
  if (( ${#evidence_entries[@]} != 0 )); then
    printf 'M1_OUTPUT already contains data; refusing stale evidence: %s\n' "$out" >&2; exit 2
  fi
fi
mkdir -p "$out" || exit 2
out=$(cd -- "$out" && pwd) || exit 2
mkdir -p "$out/gtest" "$out/gtest-coverage" "$out/coverage" || exit 2
cycles=${M1_CYCLES:-60000}
require_rt=1
if [[ ${M1_ALLOW_NON_RT:-0} == 1 ]]; then require_rt=0; fi
sim_pid=; bench_pid=; load_pid=
run() {
  local key=$1; shift
  "$@" 2>&1 | tee "$out/$key.log"
  local code=${PIPESTATUS[0]}
  printf '%s\n' "$code" > "$out/$key.status"
  return "$code"
}
cleanup() {
  local exit_code=$?
  trap - EXIT
  for pid in "$sim_pid" "$bench_pid" "$load_pid"; do
    if [[ -n $pid ]]; then kill -TERM "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; fi
  done
  python3 - "$workspace" "$out" "$exit_code" <<'PY'
import json, pathlib, re, sys, xml.etree.ElementTree as ET
root,out,exit_code=pathlib.Path(sys.argv[1]),pathlib.Path(sys.argv[2]),int(sys.argv[3])
source=(root/'repo-docs/roadmap/M1_core_data_plane/M1_ACCEPTANCE.md').read_text(encoding='utf-8')
criteria=re.findall(r'^- \[ \] \*\*([A-I]\d+)\.\*\* (.+)$',source,re.M)
result={key:('NOT_RUN','No evidence for this criterion in this run.') for key,_ in criteria}
def ok(key):
    p=out/(key+'.status')
    return p.exists() and p.read_text().strip()=='0'
def exists(key): return (out/(key+'.status')).exists()
if exists('core-build'):
    osrelease=pathlib.Path('/etc/os-release').read_text()
    result['A1']=('PASS' if ok('core-build') and 'VERSION_ID="22.04"' in osrelease and 'ID=ubuntu' in osrelease else 'FAIL' if not ok('core-build') else 'NOT_TARGET','core-build.log; requires Ubuntu 22.04 for the original criterion.')
if exists('core-tests') or exists('hardware-tests'):
    result['A3']=('PASS' if ok('core-tests') and ok('hardware-tests') else 'FAIL','core-tests.log and hardware-tests.log, including C11/C++17 contracts.')
if exists('coverage-safety'):
    state='PASS' if all(ok(k) for k in ('coverage-build','coverage-tests','coverage-safety','coverage-data')) else 'FAIL'
    result['A5']=(state,'Debug GCC safety coverage: coverage/safety.html; strict 100% line and branch gate.')
    result['D1']=(state,'Debug safety coverage and tests; no timing measurements from this build.')
if exists('coverage-core'):
    result['A4']=('PASS' if ok('coverage-core') and ok('coverage-tests') else 'FAIL','Debug GCC core coverage: coverage/core.html; 85% line gate.')
tests={}
for p in (out/'gtest').glob('*.xml'):
    tree=ET.parse(p)
    for case in tree.iter('testcase'):
        tests[(case.get('classname'),case.get('name'))]=case.get('status')=='run' and not list(case.iter('failure')) and not list(case.iter('skipped'))
for key,pairs in {
 'D2':[('SafetyShieldProperty','BoundsVelocityAccelerationAndDeterminism10k'),('SafetyShieldProperty','NonfiniteAnyActiveInputRejected')],
 'D3':[('SafetyShieldFuzz','NoCrashNoThrow10kBitPatterns')],
 'D6':[('SafetyShield','StrictnessModes')],
}.items():
    if any(p in tests for p in pairs): result[key]=('PASS' if all(tests.get(p,False) for p in pairs) else 'FAIL','GTest XML under gtest/.')
metrics=[]
for mode in ('idle','loaded'):
    p=out/(mode+'.json')
    if p.exists(): metrics.append((mode,json.loads(p.read_text())))
if len(metrics)==2:
    certified=all(m.get('rt_requested',False) for _,m in metrics)
    measured=all(m['cycles']>=60000 and m['acknowledged']>=m['cycles']-2 and m['safety_rejects']==0 and m['publish_drops']==0 for _,m in metrics)
    successful=all(ok('benchmark-'+mode) and ok('simulator-'+mode) for mode,_ in metrics)
    result['F1']=('PASS' if measured and successful else 'FAIL','Two Linux processes with no lost frames; idle.json / loaded.json (last two ACKs may still be in flight).')
    timing=all(m['safety_path_ns']['p50']<10000 and m['safety_path_ns']['p99']<50000 for _,m in metrics)
    geometry_timing=all(tests.get(('SafetyShieldTiming',name),False) for name in ('Under50usWorstCase','NonsingularGeometryAndProcessUnder50us'))
    result['D4']=('PASS' if certified and timing and measured and successful and geometry_timing else 'NOT_TARGET' if not certified else 'FAIL','Safety path upper-bound timing plus geometry timing in core-tests.log. No invented jitter threshold.')
for key in ('F2','F4'):
    result[key]=('NOT_RUN','FlatBuffers batch/compatibility deferred to M2 by ADR-006; C POD tests do not satisfy this original criterion.')
result['D8']=('PENDING_HUMAN','Requires recorded human safety code review; scripts cannot grant approval.')
result['D9']=('NOT_RUN','No independent peer-review evidence supplied.')
rows=['# M1 target evidence','',f'Process exit: {exit_code}. This is not a full M1 acceptance.','', '| ID | Result | Original criterion | Evidence |','|---|---|---|---|']
for key,description in criteria:
    state,evidence=result[key]
    rows.append('| '+key+' | '+state+' | '+description.replace('|','/')+' | '+evidence+' |')
rows+=['','## Measured timing (nanoseconds)','', '| Mode | cycles | jitter p50 | p99 | p99.9 | max | deadline misses | publish drops | safety rejects | ACKs |','|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
for mode,m in metrics:
    j=m['jitter_ns']
    rows.append(f"| {mode} | {m['cycles']} | {j['p50']} | {j['p99']} | {j['p999']} | {j['max']} | {m['deadline_misses']} | {m['publish_drops']} | {m['safety_rejects']} | {m['acknowledged']} |")
(out/'M1_ACCEPTANCE_REPORT.md').write_text('\n'.join(rows)+'\n',encoding='utf-8')
(out/'acceptance.json').write_text(json.dumps(result,indent=2)+'\n')
print(f'Evidence: {out}/M1_ACCEPTANCE_REPORT.md ({len(criteria)} criteria)')
PY
  exit "$exit_code"
}
trap cleanup EXIT
for tool in cmake ctest python3 stress-ng gcovr gcc g++; do
  command -v "$tool" >/dev/null || { printf 'Missing prerequisite: %s\n' "$tool" >&2; exit 2; }
done
[[ $cycles =~ ^[0-9]+$ && $cycles -ge 60000 && $cycles -le 10000000 ]] || { printf 'M1_CYCLES must be 60000..10000000\n' >&2; exit 2; }
build_core="$out/build-core"
build_hw="$out/build-hardware"
run core-configure cmake -S "$workspace/repo-core-kernel" -B "$build_core" -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DROBOTKERNEL_ENABLE_COVERAGE=OFF -DROBOTKERNEL_BUILD_TESTS=ON -DROBOTKERNEL_BUILD_BENCHMARK=ON -DROBOTKERNEL_STRICT_RT=ON || exit 1
run core-build cmake --build "$build_core" --parallel 4 || exit 1
run hardware-configure cmake -S "$workspace/repo-hardware" -B "$build_hw" -DCMAKE_BUILD_TYPE=Release || exit 1
run hardware-build cmake --build "$build_hw" --parallel 4 || exit 1
export GTEST_OUTPUT="xml:$out/gtest/"
run core-tests ctest --test-dir "$build_core" --output-on-failure -V --output-junit "$out/core-tests.xml" || exit 1
run hardware-tests ctest --test-dir "$build_hw" --output-on-failure -V --output-junit "$out/hardware-tests.xml" || exit 1
# Instrumented Debug is isolated from the Release timing/jitter executables.
build_coverage="$out/build-coverage"
run coverage-configure cmake -S "$workspace/repo-core-kernel" -B "$build_coverage" -DCMAKE_BUILD_TYPE=Debug -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DROBOTKERNEL_ENABLE_COVERAGE=ON -DROBOTKERNEL_STRICT_RT=ON -DROBOTKERNEL_BUILD_TESTS=ON -DROBOTKERNEL_BUILD_BENCHMARK=OFF || exit 1
run coverage-build cmake --build "$build_coverage" --parallel 4 || exit 1
run coverage-tests env GTEST_FILTER='-SafetyShieldTiming.*' GTEST_OUTPUT="xml:$out/gtest-coverage/" ctest --test-dir "$build_coverage" --output-on-failure --output-junit "$out/coverage-tests.xml" || exit 1
(
  cd -- "$workspace/repo-core-kernel" || exit 1
  status=0
  run coverage-safety gcovr "$build_coverage" --root . --filter 'src/safety/SafetyShield\.cpp$' --fail-under-line 100 --fail-under-branch 100 --html-details "$out/coverage/safety.html" --json "$out/coverage/safety.json" --print-summary || status=1
  run coverage-data python3 - "$out/coverage/safety.json" <<'PY'
import json, sys
data=json.load(open(sys.argv[1],encoding='utf-8'))
if not any(f['file'].replace('\\','/').endswith('src/safety/SafetyShield.cpp') and f.get('lines') for f in data['files']):
    raise SystemExit('No SafetyShield coverage data')
print('SafetyShield coverage data present')
PY
  if [[ $? != 0 ]]; then status=1; fi
  run coverage-core gcovr "$build_coverage" --root . --filter 'src/' --fail-under-line 85 --html-details "$out/coverage/core.html" --print-summary || status=1
  exit "$status"
) || exit 1
if [[ $require_rt == 1 && $(cat /sys/kernel/realtime 2>/dev/null || true) != 1 ]]; then
  printf 'PREEMPT_RT kernel required. For non-certifying smoke only: M1_ALLOW_NON_RT=1\n' >&2; exit 2
fi
read -r default_core default_hw < <(python3 - <<'PY'
import os
c=sorted(os.sched_getaffinity(0))
print(c[0],c[1] if len(c)>1 else c[0])
PY
)
core_cpu=${M1_CORE_CPU:-$default_core}; hardware_cpu=${M1_HARDWARE_CPU:-$default_hw}
{ uname -a; printf 'core_cpu=%s hardware_cpu=%s require_rt=%s\n' "$core_cpu" "$hardware_cpu" "$require_rt"; ulimit -a; stress-ng --version; } > "$out/environment.txt"
config="$workspace/repo-hardware/configs/m1_simulation.yaml"
overall=0
for mode in idle loaded; do
  if [[ $mode == loaded ]]; then
    stress-ng --cpu 0 --vm 1 --vm-bytes 10% --timeout "$((cycles/1000+20))s" --metrics-brief > "$out/stress-ng.log" 2>&1 &
    load_pid=$!
    sleep 1
    kill -0 "$load_pid" 2>/dev/null || { printf 'stress-ng failed to start\n' >&2; exit 1; }
  fi
  prefix="/robotcore_m1_$$_$mode"
  "$build_core/rt_benchmark" "$config" "$cycles" "$out/$mode.json" "$prefix" "$require_rt" "$core_cpu" > "$out/benchmark-$mode.log" 2>&1 &
  bench_pid=$!
  ready=0
  for ((attempt=0; attempt<100; attempt++)); do
    if grep -q SHM_READY "$out/benchmark-$mode.log"; then ready=1; break; fi
    kill -0 "$bench_pid" 2>/dev/null || break
    sleep 0.02
  done
  if [[ $ready != 1 ]]; then cat "$out/benchmark-$mode.log"; exit 1; fi
  "$build_hw/hardware_sim" "$config" "$prefix" "$require_rt" "$hardware_cpu" > "$out/simulator-$mode.log" 2>&1 &
  sim_pid=$!
  wait "$bench_pid"; code=$?; bench_pid=
  printf '%s\n' "$code" > "$out/benchmark-$mode.status"
  cat "$out/benchmark-$mode.log"
  kill -TERM "$sim_pid" 2>/dev/null || true
  wait "$sim_pid"; sim_code=$?; sim_pid=
  printf '%s\n' "$sim_code" > "$out/simulator-$mode.status"
  if [[ $code != 0 || $sim_code != 0 ]]; then overall=1; fi
  if [[ -n $load_pid ]]; then
    kill -0 "$load_pid" 2>/dev/null || { printf 'stress-ng stopped before benchmark ended\n' >&2; overall=1; }
    kill -TERM "$load_pid" 2>/dev/null || true; wait "$load_pid" 2>/dev/null || true; load_pid=
  fi
done
exit "$overall"
