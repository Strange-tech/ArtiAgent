# ArtiAgent

ArtiAgent turns the virtual joints of a URDF model into physical parts in Blender. It measures the existing geometry to design connections (C1), then tests travel, unintended motion, retention, and assembly. When a check finds a counterexample, the agent can replay it, revise the design, and request independent verification (C2).

## Quick start

Run the [scissor lift](test_models/scissor-lift/) in **PowerShell on Windows**. The goal is to turn the handwheel and lift the platform through contact between the parts. ArtiAgent runs both stages automatically.

### 1. Set up the environment

Install Git, Conda, [Codex CLI](https://developers.openai.com/codex/cli/), [Blender 5.2 LTS](https://www.blender.org/download/), and a MinGW-w64 C++17 compiler with `c++.exe` on your PATH. Install [Bambu Studio](https://bambulab.com/en/download/studio) for the local A1 slicing check. Run from a terminal that allows Blender to start in a Windows AppContainer.

For the MP4 replay, put [FFmpeg](https://ffmpeg.org/download.html) with the `libx264` encoder on your PATH. The other exports work without FFmpeg.

```powershell
git clone https://github.com/Strange-tech/ArtiAgent.git
cd ArtiAgent
conda create -n artiagent python=3.12 -y
conda activate artiagent
python -m pip install -r requirements.txt -r requirements-generation.txt mujoco==4.1.0
codex login
```

### 2. Run the scissor lift

Run `.\run.ps1` in the same terminal. It creates a fresh directory under `outputs/`, combines the 17 prescribed poses with the handwheel drive settings, and shows live progress. Use `.\run.ps1 -PrepareOnly` to stop after local setup.

**A full run sends the task, relevant inputs, and tool feedback to OpenAI and uses your Codex quota.**

<details>
<summary>Equivalent commands for running each step manually</summary>

```powershell
$model = "test_models/scissor-lift"
$run = "outputs/scissor-$(Get-Date -Format yyyyMMdd-HHmmss)"
$session = "$run/session"
New-Item -ItemType Directory -Path $run -ErrorAction Stop | Out-Null
Write-Output "Saving results to $run"

python main.py prepare "$model/model.urdf" --work "$run/source"
if ($LASTEXITCODE) { throw "Model preparation failed" }

$contract = Get-Content "$model/contract.json" -Raw | ConvertFrom-Json
$drive = Get-Content "$model/mechanisms.json" -Raw | ConvertFrom-Json
$contract | Add-Member -NotePropertyName mechanisms -NotePropertyValue $drive.mechanisms
$contract | ConvertTo-Json -Depth 100 | Set-Content "$run/contract.json" -Encoding utf8

$frozen = python main.py freeze $session --source "$run/source" --contract "$run/contract.json"
if ($LASTEXITCODE) { throw "Could not freeze the session" }
$anchor = ($frozen | ConvertFrom-Json).anchor
$anchor | Set-Content "$run/anchor.txt" -Encoding ascii

$env:ARTIAGENT_BAMBU_PRESET = "a1-pla"
$prompt = "Design a scissor lift that can be assembled and driven through its full travel by the handwheel alone. Refine the design using counterexamples, then verify the final candidate and assess its function."
python main.py generate $session $anchor --progress --acceptance joint-function $prompt > "$run/result.json"
```

</details>

### 3. Find the results

Open the new `outputs/scissor-<timestamp>/` folder. After a build, ArtiAgent automatically exports the available files even when the functional assessment is inconclusive.

| File | What to look for |
| --- | --- |
| `model.blend` | Editable part meshes at rest, in millimetres, with materials, lighting and a camera. |
| `preview.html` | Open locally in a WebGL browser. Drag the handwheel slider or press Play to explore the prescribed C1 motion. |
| `assembly.png` | Colour view of the assembled parts. |
| `exploded.png` | Separated parts for inspection. The layout does not specify an assembly order. |
| `simulation.mp4` | C2 replay of recorded MuJoCo poses. Each trial shows the driver position, simulated time and outcome. |
| `verification.html` | Interactive C2 paths, replayed landmark distances and available bounds for each joint. |
| `plate-01.3mf` | Open the arranged plate in Bambu Studio to inspect the parts and placement. |
| `plate-01.sliced.3mf` | Open the saved slice in Bambu Studio to preview the toolpaths. Exported when that plate's slice check passes. |

Additional plates keep their numbers (`plate-02.3mf`, `plate-02.sliced.3mf`, and so on). Check `exports.skipped` for missing slices and review the C2 manufacturing report before printing. A successful slice alone does not establish print readiness.

Check `result.json` for the verdict. `evidence.report` points to the verified build and its STL files. The C1 preview follows the specified coordinates. Use the C2 results to assess contact-driven motion, completed cycles and retention. A timeout leaves the incomplete trial visible in the video.

The `exports` field lists written files and errors. A missing trial or unavailable encoder leaves the MP4 out. To fill in missing files from a saved run after installing a dependency, run the command below with your experiment folder. It preserves existing files and uses no Codex quota.

```powershell
python main.py export-results (Read-Host "Path to your experiment directory")
```

The `session/` directory contains the readable timeline (`codex-*.progress.log`), client diagnostics (`codex-*.stderr.log`), original events (`codex-*.jsonl`), and audited calls (`audit.jsonl`). If the terminal shows a connection retry, check for subsequent agent updates before restarting.
