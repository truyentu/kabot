#!/usr/bin/env bash
# Wave 3 V6-U7B Cloud Linux GPU Bootstrap & DP3 (MIT) Training/Bridge Runner (ADR-011)
# Commercial-clean: MIT/Apache-2.0/BSD only. 0 vendored repos/weights. 0 CC BY-NC assets.
set -euo pipefail

REPO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
WORK_DIR="${GRC_V6_U7B_WORK_DIR:-$HOME/grc_v6_u7b_run}"
ROBOT_YAML="${GRC_ROBOT_YAML:-$REPO_DIR/../repo-controller-app/tests/fixtures/robot_package_e2_valid.yaml}"
NUM_DEMOS="${GRC_ORACLE_DEMOS:-30}"
BACKEND="${GRC_SIM_BACKEND:-maniskill3}"
DP3_BACKEND="${GRC_DP3_BACKEND:-dp3-mit-torch}"
DP3_EPOCHS="${GRC_DP3_EPOCHS:-120}"
EVAL_EPISODES="${GRC_EVAL_EPISODES:-10}"
ENABLE_ACTIVE="${GRC_ENABLE_ACTIVE_EVAL:-0}"
OP_CONFIRMED="${GRC_OPERATOR_CONFIRMED:-0}"
BRIDGE_ONLY="${GRC_EVAL_BRIDGE_ONLY:-0}"
RUN_TAG="${GRC_RUN_TAG:-$(date -u +%Y%m%d_%H%M%S)}"
SESSION_ID="${GRC_SESSION_ID:-v6_u7b_${RUN_TAG//./_}}"
DP3_COMMIT_SHA="47385d9d6f5bde3f2ebdf2400ecb8261cc9e6b97"
ORACLE_OUT="$WORK_DIR/oracle_${RUN_TAG}"; EVAL_OUT="$WORK_DIR/dp3_eval_${RUN_TAG}"; VENV_DIR="$WORK_DIR/.venv"
ROBOT_BASE="$(basename -- "$ROBOT_YAML")"; ROBOT_STEM="${ROBOT_BASE%.*}"; [[ -n "$ROBOT_STEM" ]] || ROBOT_STEM="$ROBOT_BASE"

echo "[V6-U7B] Preflight: verifying Linux + NVIDIA GPU + args + scratch isolation..."
[[ "$BACKEND" == "maniskill3" || "$BACKEND" == "kinematic-cpu" ]] || { echo "ERROR: Invalid GRC_SIM_BACKEND=$BACKEND" >&2; exit 1; }
[[ "$DP3_BACKEND" == "dp3-mit-torch" || "$DP3_BACKEND" == "smoke-knn" ]] || { echo "ERROR: Invalid GRC_DP3_BACKEND=$DP3_BACKEND" >&2; exit 1; }
[[ "$NUM_DEMOS" =~ ^0{0,4}[1-9][0-9]{0,2}$ ]] && (( 10#$NUM_DEMOS >= 1 && 10#$NUM_DEMOS <= 200 )) || { echo "ERROR: Invalid GRC_ORACLE_DEMOS=$NUM_DEMOS" >&2; exit 1; }
[[ "$DP3_EPOCHS" =~ ^0{0,4}[1-9][0-9]{0,4}$ ]] && (( 10#$DP3_EPOCHS >= 1 && 10#$DP3_EPOCHS <= 10000 )) || { echo "ERROR: Invalid GRC_DP3_EPOCHS=$DP3_EPOCHS" >&2; exit 1; }
[[ "$EVAL_EPISODES" =~ ^0{0,4}[1-9][0-9]{0,2}$ ]] && (( 10#$EVAL_EPISODES >= 1 && 10#$EVAL_EPISODES <= 200 )) || { echo "ERROR: Invalid GRC_EVAL_EPISODES=$EVAL_EPISODES" >&2; exit 1; }
[[ "$ENABLE_ACTIVE" == "0" || "$ENABLE_ACTIVE" == "1" ]] || { echo "ERROR: Invalid GRC_ENABLE_ACTIVE_EVAL=$ENABLE_ACTIVE" >&2; exit 1; }
[[ "$OP_CONFIRMED" == "0" || "$OP_CONFIRMED" == "1" ]] || { echo "ERROR: Invalid GRC_OPERATOR_CONFIRMED=$OP_CONFIRMED" >&2; exit 1; }
[[ "$BRIDGE_ONLY" == "0" || "$BRIDGE_ONLY" == "1" ]] || { echo "ERROR: Invalid GRC_EVAL_BRIDGE_ONLY=$BRIDGE_ONLY" >&2; exit 1; }
[[ "$ENABLE_ACTIVE" == "0" || "$OP_CONFIRMED" == "1" ]] || { echo "ERROR: GRC_ENABLE_ACTIVE_EVAL=1 requires GRC_OPERATOR_CONFIRMED=1" >&2; exit 1; }
[[ "$BRIDGE_ONLY" == "0" || -n "${GRC_CTRL_REP:-}" ]] || { echo "ERROR: GRC_EVAL_BRIDGE_ONLY=1 requires GRC_CTRL_REP" >&2; exit 1; }
[[ "$RUN_TAG" =~ ^[A-Za-z0-9._-]+$ && "$RUN_TAG" != *..* ]] || { echo "ERROR: Invalid GRC_RUN_TAG=$RUN_TAG" >&2; exit 1; }
[[ "$SESSION_ID" =~ ^[A-Za-z0-9_-]{1,128}$ ]] || { echo "ERROR: Invalid GRC_SESSION_ID=$SESSION_ID" >&2; exit 1; }
for cmd in nvidia-smi python3 git; do command -v "$cmd" >/dev/null || { echo "ERROR: $cmd required" >&2; exit 1; }; done
nvidia-smi --query-gpu=name,memory.total --format=csv,noheader
test -f "$ROBOT_YAML" || { echo "ERROR: Missing robot package YAML: $ROBOT_YAML" >&2; exit 1; }
WORK_ABS="$(python3 -c 'import os,sys; print(os.path.realpath(sys.argv[1]))' "$WORK_DIR")"
case "$WORK_ABS" in "$REPO_DIR"|"$REPO_DIR"/*) echo "ERROR: GRC_V6_U7B_WORK_DIR must be outside repo ($REPO_DIR)" >&2; exit 1 ;; esac

if [[ "$BRIDGE_ONLY" == "0" ]]; then
  mkdir -p "$WORK_DIR/urdf" "$ORACLE_OUT" "$WORK_DIR/dp3_out"
  [[ -d "$VENV_DIR" ]] || python3 -m venv "$VENV_DIR"
  # shellcheck disable=SC1091
  source "$VENV_DIR/bin/activate"
  pip install --upgrade pip wheel
  pip install -r "$REPO_DIR/training/requirements-gpu.txt"
else
  test -f "$VENV_DIR/bin/activate" || { echo "ERROR: Missing venv at $VENV_DIR for GRC_EVAL_BRIDGE_ONLY=1" >&2; exit 1; }
  # shellcheck disable=SC1091
  source "$VENV_DIR/bin/activate"
fi

CKPT_EXT="$([[ "$DP3_BACKEND" == "smoke-knn" ]] && echo npz || echo pt)"
CKPT_PATH="$WORK_DIR/dp3_out/dp3_${RUN_TAG}.${CKPT_EXT}"

if [[ "$BRIDGE_ONLY" == "0" ]]; then
  echo "[V6-U7B] Step 1: Generate clean-room GRC URDF (0 CC BY-NC assets)..."
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m sim.grc_urdf_generator \
    --yaml "$ROBOT_YAML" --output "$WORK_DIR/urdf/${ROBOT_STEM}.urdf" --include-gripper

  echo "[V6-U7B] Step 2: Collect $NUM_DEMOS PickPlaceWorkpiece-GRC-v0 demos -> LeRobotDataset v3.0 + Gates..."
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m sim.maniskill3_grc_pickplace \
    --robot-yaml "$ROBOT_YAML" --output "$ORACLE_OUT" \
    --num-demos "$((10#$NUM_DEMOS))" --fps 30 --backend "$BACKEND" --img-size 128

  echo "[V6-U7B] Step 3: Fetch pinned DP3 (MIT) @ $DP3_COMMIT_SHA into scratch $WORK_DIR/dp3_mit (never vendored in repo)..."
  if [[ ! -d "$WORK_DIR/dp3_mit/.git" ]]; then
    git init "$WORK_DIR/dp3_mit"
    git -C "$WORK_DIR/dp3_mit" remote add origin https://github.com/YanjieZe/3D-Diffusion-Policy.git
  else
    git -C "$WORK_DIR/dp3_mit" remote set-url origin https://github.com/YanjieZe/3D-Diffusion-Policy.git
  fi
  git -C "$WORK_DIR/dp3_mit" fetch --depth 1 origin "$DP3_COMMIT_SHA"
  git -C "$WORK_DIR/dp3_mit" checkout --detach FETCH_HEAD
fi
ACTUAL_SHA="$(git -C "$WORK_DIR/dp3_mit" rev-parse HEAD)"
[[ "$ACTUAL_SHA" == "$DP3_COMMIT_SHA" ]] || { echo "ERROR: DP3 SHA mismatch ($ACTUAL_SHA != $DP3_COMMIT_SHA)" >&2; exit 1; }
git -C "$WORK_DIR/dp3_mit" diff --quiet HEAD || { echo "ERROR: DP3 scratch repo has dirty tracked files" >&2; exit 1; }
grep -qi "MIT License" "$WORK_DIR/dp3_mit/LICENSE" && ! grep -Eqi "agpl|non-commercial" "$WORK_DIR/dp3_mit/LICENSE" || { echo "ERROR: DP3 LICENSE audit failed" >&2; exit 1; }

if [[ "$BRIDGE_ONLY" == "0" ]]; then
  echo "[V6-U7B] Step 4: Train DP3 ($DP3_BACKEND, cropped XYZ 0-color) -> $CKPT_PATH..."
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.dp3_grc_adapter train \
    --dataset "$ORACLE_OUT/lerobot_v3" --checkpoint "$CKPT_PATH" \
    --backend "$DP3_BACKEND" --dp3-repo "$WORK_DIR/dp3_mit" --robot-yaml "$ROBOT_YAML" \
    --epochs "$((10#$DP3_EPOCHS))" --num-points 256 --horizon 8 --n-obs-steps 2 --n-action-steps 6

  echo "[V6-U7B] Step 5: Digital Twin Policy Gate ($EVAL_EPISODES holdout episodes, $BACKEND, seed=1042)..."
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.dp3_grc_adapter eval-sim \
    --checkpoint "$CKPT_PATH" --robot-yaml "$ROBOT_YAML" --output "$EVAL_OUT" \
    --dp3-repo "$WORK_DIR/dp3_mit" --sim-backend "$BACKEND" --num-episodes "$((10#$EVAL_EPISODES))" --img-size 128 --seed 1042
else
  test -f "$CKPT_PATH" && test -d "$ORACLE_OUT/lerobot_v3" || { echo "ERROR: Missing trained checkpoint or dataset for RUN_TAG=$RUN_TAG" >&2; exit 1; }
fi

if [[ -n "${GRC_CTRL_REP:-}" ]]; then
  BRIDGE_ARGS=(--checkpoint "$CKPT_PATH" --dp3-repo "$WORK_DIR/dp3_mit" --dataset "$ORACLE_OUT/lerobot_v3" --robot-yaml "$ROBOT_YAML" --ctrl-rep "$GRC_CTRL_REP" --session-id "$SESSION_ID" --cycles 8)
  [[ -n "${GRC_PERC_REP:-}" ]] && BRIDGE_ARGS+=(--perc-rep "$GRC_PERC_REP")
  [[ -n "${GRC_VLA_PUB_BIND:-}" ]] && BRIDGE_ARGS+=(--vla-pub-bind "$GRC_VLA_PUB_BIND")
  [[ -n "${GRC_VLA_PULL_BIND:-}" ]] && BRIDGE_ARGS+=(--vla-pull-bind "$GRC_VLA_PULL_BIND")
  [[ -n "${GRC_VLA_PUB_OVERRIDE:-}" ]] && BRIDGE_ARGS+=(--vla-pub-override "$GRC_VLA_PUB_OVERRIDE")
  [[ -n "${GRC_VLA_PULL_OVERRIDE:-}" ]] && BRIDGE_ARGS+=(--vla-pull-override "$GRC_VLA_PULL_OVERRIDE")
  [[ -n "${GRC_TUNNEL_HOST:-}" ]] && BRIDGE_ARGS+=(--tunnel-host "$GRC_TUNNEL_HOST")
  echo "[V6-U7B] Step 6a: Live SHADOW_CANARY (0-PUSH, D9 Energy Score only)..."
  PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.dp3_grc_adapter eval-bridge "${BRIDGE_ARGS[@]}" --lane SHADOW_CANARY
  if [[ "$ENABLE_ACTIVE" == "1" ]]; then
    echo "[V6-U7B] Step 6b: Live ACTIVE_LEAF_SKILL (operator_confirmed=1, OOD gate + SafetyShield v2)..."
    PYTHONPATH="$REPO_DIR${PYTHONPATH:+:$PYTHONPATH}" python -m training.dp3_grc_adapter eval-bridge "${BRIDGE_ARGS[@]}" --lane ACTIVE_LEAF_SKILL --operator-confirmed
  fi
fi
echo "[V6-U7B] COMPLETE: Dataset=$ORACLE_OUT/lerobot_v3 | Checkpoint=$CKPT_PATH | Gate=$EVAL_OUT/digital_twin_policy_gate.json"
