#!/usr/bin/env bash
# Wave 3 V6-U8 Cloud Linux GPU Runner: SmolVLA 450M (Apache-2.0) + Force Clean-Room + RTC (R3, ADR-011)
# Commercial-clean: Apache-2.0/MIT/BSD only. 0 vendored weights. 0 AGPL/CC BY-NC assets.
set -euo pipefail
REPO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
WORK_DIR="${GRC_V6_U8_WORK_DIR:-$HOME/grc_v6_u8_run}"; ROBOT_YAML="${GRC_ROBOT_YAML:-$REPO_DIR/../repo-controller-app/tests/fixtures/robot_package_e2_valid.yaml}"
CONTACT_TASK="${GRC_CONTACT_TASK:-surface_wiping}"; NUM_DEMOS="${GRC_ORACLE_DEMOS:-20}"; BACKEND="${GRC_SIM_BACKEND:-maniskill3}"
SMOLVLA_BACKEND="${GRC_SMOLVLA_BACKEND:-smolvla-lerobot-torch}"; EPOCHS="${GRC_SMOLVLA_EPOCHS:-40}"; EVAL_EPISODES="${GRC_EVAL_EPISODES:-10}"
BRANCH="${GRC_VLA_BRANCH:-BRANCH_5A}"; ENABLE_ACTIVE="${GRC_ENABLE_ACTIVE_EVAL:-0}"; OP_CONFIRMED="${GRC_OPERATOR_CONFIRMED:-0}"; BRIDGE_ONLY="${GRC_EVAL_BRIDGE_ONLY:-0}"; ALLOW_LGPL_RD="${GRC_ALLOW_LGPL_RD:-0}"
RUN_TAG="${GRC_RUN_TAG:-$(date -u +%Y%m%d_%H%M%S)}"; SESSION_ID="${GRC_SESSION_ID:-v6_u8_${RUN_TAG//./_}}"
echo "[V6-U8] Preflight: verifying Linux + NVIDIA GPU + args + license hygiene + scratch isolation..."
[[ "$CONTACT_TASK" == "peg_in_hole" || "$CONTACT_TASK" == "surface_wiping" ]] || { echo "ERROR: Invalid GRC_CONTACT_TASK=$CONTACT_TASK" >&2; exit 1; }
[[ "$BACKEND" == "maniskill3" || "$BACKEND" == "kinematic-cpu" ]] || { echo "ERROR: Invalid GRC_SIM_BACKEND=$BACKEND" >&2; exit 1; }
[[ "$SMOLVLA_BACKEND" == "smolvla-lerobot-torch" || "$SMOLVLA_BACKEND" == "smoke-force-flow" ]] || { echo "ERROR: Invalid GRC_SMOLVLA_BACKEND=$SMOLVLA_BACKEND" >&2; exit 1; }
[[ "$BRANCH" == "BRANCH_5A" || "$BRANCH" == "BRANCH_5B" ]] || { echo "ERROR: Invalid GRC_VLA_BRANCH=$BRANCH" >&2; exit 1; }
[[ "$NUM_DEMOS" =~ ^0{0,4}[1-9][0-9]{0,2}$ ]] && (( 10#$NUM_DEMOS >= 1 && 10#$NUM_DEMOS <= 200 )) || { echo "ERROR: Invalid GRC_ORACLE_DEMOS=$NUM_DEMOS" >&2; exit 1; }
[[ "$EPOCHS" =~ ^0{0,4}[1-9][0-9]{0,4}$ ]] && (( 10#$EPOCHS >= 1 && 10#$EPOCHS <= 10000 )) || { echo "ERROR: Invalid GRC_SMOLVLA_EPOCHS=$EPOCHS" >&2; exit 1; }
[[ "$EVAL_EPISODES" =~ ^0{0,4}[1-9][0-9]{0,2}$ ]] && (( 10#$EVAL_EPISODES >= 1 && 10#$EVAL_EPISODES <= 200 )) || { echo "ERROR: Invalid GRC_EVAL_EPISODES=$EVAL_EPISODES" >&2; exit 1; }
[[ "$ENABLE_ACTIVE" == "0" || "$ENABLE_ACTIVE" == "1" ]] && [[ "$OP_CONFIRMED" == "0" || "$OP_CONFIRMED" == "1" ]] && [[ "$BRIDGE_ONLY" == "0" || "$BRIDGE_ONLY" == "1" ]] || { echo "ERROR: Invalid boolean flag" >&2; exit 1; }
[[ "$ALLOW_LGPL_RD" == "0" || "$ALLOW_LGPL_RD" == "1" ]] || { echo "ERROR: Invalid GRC_ALLOW_LGPL_RD=$ALLOW_LGPL_RD" >&2; exit 1; }
[[ "$ENABLE_ACTIVE" == "0" || "$OP_CONFIRMED" == "1" ]] || { echo "ERROR: GRC_ENABLE_ACTIVE_EVAL=1 requires GRC_OPERATOR_CONFIRMED=1" >&2; exit 1; }
[[ "$BRIDGE_ONLY" == "0" || -n "${GRC_CTRL_REP:-}" ]] || { echo "ERROR: GRC_EVAL_BRIDGE_ONLY=1 requires GRC_CTRL_REP" >&2; exit 1; }
[[ "$RUN_TAG" =~ ^[A-Za-z0-9._-]+$ && "$RUN_TAG" != *..* ]] || { echo "ERROR: Invalid GRC_RUN_TAG=$RUN_TAG" >&2; exit 1; }
[[ "$SESSION_ID" =~ ^[A-Za-z0-9_-]{1,128}$ ]] || { echo "ERROR: Invalid GRC_SESSION_ID=$SESSION_ID" >&2; exit 1; }
for cmd in nvidia-smi python3; do command -v "$cmd" >/dev/null || { echo "ERROR: $cmd required" >&2; exit 1; }; done
nvidia-smi --query-gpu=name,memory.total --format=csv,noheader
test -f "$ROBOT_YAML" || { echo "ERROR: Missing robot package YAML: $ROBOT_YAML" >&2; exit 1; }
REPO_ABS="$(cd "$REPO_DIR" && python3 -c 'import os; print(os.path.normcase(os.path.realpath(".")))')"
WORK_ABS="$(python3 -c 'import os,sys; r,wr=sys.argv[1],os.path.realpath(sys.argv[2]); w=os.path.normcase(wr); ok=(os.path.splitdrive(r)[0]!=os.path.splitdrive(w)[0]) or (os.path.commonpath([r,w])!=r); print(wr if ok else ""); sys.exit(0 if ok else 1)' "$REPO_ABS" "$WORK_DIR")" || { echo "ERROR: GRC_V6_U8_WORK_DIR must be outside repo ($REPO_DIR)" >&2; exit 1; }
WORK_DIR="$WORK_ABS"; ORACLE_OUT="$WORK_DIR/contact_${CONTACT_TASK}_${RUN_TAG}"; EVAL_OUT="$WORK_DIR/smolvla_eval_${CONTACT_TASK}_${RUN_TAG}"; VENV_DIR="$WORK_DIR/.venv"
if [[ "$BRIDGE_ONLY" == "0" ]]; then
  mkdir -p "$ORACLE_OUT" "$WORK_DIR/smolvla_out"; [[ -d "$VENV_DIR" ]] || python3 -m venv "$VENV_DIR"
else
  test -f "$VENV_DIR/bin/activate" || { echo "ERROR: Missing venv at $VENV_DIR for GRC_EVAL_BRIDGE_ONLY=1" >&2; exit 1; }
fi
# shellcheck disable=SC1091
source "$VENV_DIR/bin/activate"
if [[ "$BRIDGE_ONLY" == "0" ]]; then pip install --upgrade pip wheel; pip install -r "$REPO_DIR/training/requirements-gpu.txt"; fi
if [[ "$ALLOW_LGPL_RD" == "1" ]]; then
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.smolvla_force_adapter audit-env --allow-lgpl-rd
else
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.smolvla_force_adapter audit-env
fi
CKPT_PATH="$WORK_DIR/smolvla_out/smolvla_${CONTACT_TASK}_${RUN_TAG}.$([[ "$SMOLVLA_BACKEND" == "smoke-force-flow" ]] && echo npz || echo pt)"
if [[ "$BRIDGE_ONLY" == "0" ]]; then
  echo "[V6-U8] Step 1: Collect $NUM_DEMOS $CONTACT_TASK demos (100 Hz F/T) -> LeRobotDataset v3.0 + Gates..."
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m sim.maniskill3_grc_contact_tasks --task "$CONTACT_TASK" --robot-yaml "$ROBOT_YAML" --output "$ORACLE_OUT" --num-demos "$((10#$NUM_DEMOS))" --fps 30 --backend "$BACKEND" --img-size 128
  echo "[V6-U8] Step 2: Train SmolVLA 450M (Apache-2.0) + Clean-Room Post-VLM Force-VIB ($SMOLVLA_BACKEND)..."
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.smolvla_force_adapter train --dataset "$ORACLE_OUT/lerobot_v3" --checkpoint "$CKPT_PATH" --backend "$SMOLVLA_BACKEND" --task "$CONTACT_TASK" --horizon 16 --execute-horizon 8 --epochs "$((10#$EPOCHS))"
  echo "[V6-U8] Step 3: Contact Digital Twin Gate under RTC 40-150 ms latency (holdout seed=1042)..."
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.smolvla_force_adapter eval-sim --checkpoint "$CKPT_PATH" --robot-yaml "$ROBOT_YAML" --output "$EVAL_OUT" --sim-backend "$BACKEND" --num-episodes "$((10#$EVAL_EPISODES))" --img-size 128 --latency-min-ms 40 --latency-max-ms 150 --seed 1042
else
  test -f "$CKPT_PATH" && test -d "$ORACLE_OUT/lerobot_v3" || { echo "ERROR: Missing trained checkpoint or dataset for RUN_TAG=$RUN_TAG" >&2; exit 1; }
fi
if [[ -n "${GRC_CTRL_REP:-}" ]]; then
  BRIDGE_ARGS=(--checkpoint "$CKPT_PATH" --dataset "$ORACLE_OUT/lerobot_v3" --ctrl-rep "$GRC_CTRL_REP" --session-id "$SESSION_ID" --branch "$BRANCH" --cycles 8)
  [[ -n "${GRC_PERC_REP:-}" ]] && BRIDGE_ARGS+=(--perc-rep "$GRC_PERC_REP"); [[ -n "${GRC_VLA_PUB_BIND:-}" ]] && BRIDGE_ARGS+=(--vla-pub-bind "$GRC_VLA_PUB_BIND")
  [[ -n "${GRC_VLA_PULL_BIND:-}" ]] && BRIDGE_ARGS+=(--vla-pull-bind "$GRC_VLA_PULL_BIND"); [[ -n "${GRC_VLA_PUB_OVERRIDE:-}" ]] && BRIDGE_ARGS+=(--vla-pub-override "$GRC_VLA_PUB_OVERRIDE")
  [[ -n "${GRC_VLA_PULL_OVERRIDE:-}" ]] && BRIDGE_ARGS+=(--vla-pull-override "$GRC_VLA_PULL_OVERRIDE"); [[ -n "${GRC_TUNNEL_HOST:-}" ]] && BRIDGE_ARGS+=(--tunnel-host "$GRC_TUNNEL_HOST")
  echo "[V6-U8] Step 4a: Live SHADOW_CANARY (0-PUSH, D9 Energy Score only)..."
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.smolvla_force_adapter eval-bridge "${BRIDGE_ARGS[@]}" --lane SHADOW_CANARY
  if [[ "$ENABLE_ACTIVE" == "1" ]]; then
    echo "[V6-U8] Step 4b: Live ACTIVE_LEAF_SKILL VLA_COORD_HYBRID_COMPLIANCE ($BRANCH, RTC 40-120 ms)..."
    PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.smolvla_force_adapter eval-bridge "${BRIDGE_ARGS[@]}" --lane ACTIVE_LEAF_SKILL --operator-confirmed
  fi
fi
echo "[V6-U8] COMPLETE: Task=$CONTACT_TASK | Dataset=$ORACLE_OUT/lerobot_v3 | Checkpoint=$CKPT_PATH | Gate=$EVAL_OUT/digital_twin_policy_gate.json"
