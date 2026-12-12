#!/bin/bash
# A terminal launcher for an existing URDF. The expensive step is explicit.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
run=no
if [[ ${1:-} == "--run" ]]; then
  run=yes
  shift
fi
case $# in
  0) urdf="$ROOT/outputs/ten-native-Dq74oGD0/07/virtual/model.urdf"
     contract="$ROOT/generation/lamp07.contract.json" ;;
  2) urdf=$1; contract=$2 ;;
  *) echo 'bash generation/run_urdf.sh [--run] [model.urdf contract.json]' >&2; exit 1 ;;
esac
[[ -f "$urdf" && -f "$contract" ]] || { echo "Check URDF and contract paths" >&2; exit 1; }
urdf=$(python -c 'from pathlib import Path; import sys; print(Path(sys.argv[1]).resolve())' "$urdf")
contract=$(python -c 'from pathlib import Path; import sys; print(Path(sys.argv[1]).resolve())' "$contract")
cd "$ROOT"
parent=${ARTIAGENT_RUNS:-"$ROOT/outputs"}
mkdir -p "$parent"
R=$(mktemp -d "$parent/from-urdf-XXXXXXXX")
R=$(cd "$R" && pwd)
echo "Experiment directory  $R"
cp "$contract" "$R/contract.json"
python main.py prepare "$urdf" --work "$R/source" > "$R/input.json"
echo "Prepared  $R/source/source.json"
python main.py freeze "$R/session" --source "$R/source" --contract "$R/contract.json" > "$R/frozen.json"
A=$(python -c 'import json,sys; print(json.load(open(sys.argv[1]))["anchor"])' "$R/frozen.json")
printf '%s\n' "$A" > "$R/anchor"
echo "C1  $R/session/seed/synthesis.json"
python - "$R" <<'PY'
from pathlib import Path
import json, sys
seed = Path(sys.argv[1])/"session"/"seed"
for j in json.loads((seed/"source.json").read_text())["joints"]:
    print(j["name"], j["type"], "XYZ mm", j["origin_mm"], "limits (rad or mm)", j["limits"])
c2 = json.loads((seed/"c2_contract.json").read_text())
if "unavailable" in c2:
    print("Independent verification unavailable:", c2["unavailable"])
PY
if [[ $run == no ]]; then
  echo "Local analysis complete. No Codex client started."
  exit 0
fi
if ! command -v codex >/dev/null 2>&1; then
  export PATH="$PATH:/Applications/ChatGPT.app/Contents/Resources/codex-cli/CodexCLI.app/Contents/MacOS"
fi
command -v codex >/dev/null || { echo 'Codex CLI unavailable' >&2; exit 1; }
export ARTIAGENT_BAMBU_PRESET=${ARTIAGENT_BAMBU_PRESET:-a1-pla}
export ARTIAGENT_FREE_DYNAMICS=${ARTIAGENT_FREE_DYNAMICS:-1}
export ARTIAGENT_DYNAMICS_CYCLES=${ARTIAGENT_DYNAMICS_CYCLES:-10}
export ARTIAGENT_ROBUSTNESS=${ARTIAGENT_ROBUSTNESS:-1}
echo "Starting restricted Codex CLI. Model inputs and tool feedback go to OpenAI and use your Codex quota."
echo "Progress  $R/session/audit.jsonl"
prompt='从当前虚拟关节和 C1 几何证据出发，自主选择实体机构并用 Blender 建模。保护编辑区外的外形，保留规定行程和可验证的装配路线。根据 C2 的实际反例迭代。完整验证时检查 categories.constraint_integrity.environment 和 manufacturability 中的公差读数，特别检查倒置和侧放脱落。按物体功能解释保角或自由转动。不得降低检查要求。对最终候选执行 verify 和 assess_function，用中文报告实测数据、未验证项和文件位置。'
prompt+=" 若合同包含 joint_use，按用途在 plan.joint_operations 逐轴声明使用操作与协议，自主比较机构。检查 categories.constraint_integrity.operation，区分未加载的控制实验和使用中的工作状态，未知的材料参数只能作条件估计。"
rc=0
python main.py generate "$R/session" "$A" --acceptance joint-function "$prompt" > "$R/result.json" 2> "$R/client.log" || rc=$?
if ! headhash=$(python -c 'import json,sys;print(json.load(open(sys.argv[1]))["evidence"]["audit_head"])' "$R/result.json" 2>/dev/null); then
  echo "No final audit head. Check $R/client.log and $R/session" >&2
  exit 1
fi
python main.py review "$R/session" "$A" --head "$headhash" > "$R/review.json"
python - "$R/review.json" <<'PY'
import json, sys
x = json.load(open(sys.argv[1]))
print("Current verified candidate", x.get("current_verification"))
print("Full report", x.get("report"))
print("Function", x.get("functional_assessment"))
print("Digital goals", x.get("function_targets"))
print("Automatic checks", x.get("automatic_checks"))
PY
echo "Audit  $R/review.json"
exit "$rc"
