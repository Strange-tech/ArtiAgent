param([switch]$PrepareOnly)

$ErrorActionPreference = 'Stop'
$main = Join-Path $PSScriptRoot 'main.py'
$model = Join-Path $PSScriptRoot 'test_models/scissor-lift'
$run = Join-Path $PSScriptRoot "outputs/scissor-$(Get-Date -Format yyyyMMdd-HHmmss)"

New-Item -ItemType Directory -Path $run | Out-Null
Write-Host "实验目录 $run"
$session = Join-Path $run 'session'

# 准备输入模型
Write-Host '[1/4] 导入剪叉台 URDF 并检查网格'
$prepared = python $main prepare "$model/model.urdf" --work "$run/source"
if ($LASTEXITCODE -ne 0) { throw "模型准备失败 $prepared" }
$prepared | Set-Content "$run/input.json" -Encoding UTF8
$source = $prepared | ConvertFrom-Json
Write-Host "输入网格 $($source.source_quality.Count) 个，关节 $($source.joints.Count) 个"

# 加载机构配置
$c = Get-Content "$model/contract.json" -Raw -Encoding UTF8 | ConvertFrom-Json
$m = Get-Content "$model/mechanisms.json" -Raw -Encoding UTF8 | ConvertFrom-Json
$c | Add-Member -NotePropertyName mechanisms -NotePropertyValue $m.mechanisms
$c | ConvertTo-Json -Depth 100 | Set-Content "$run/contract.json" -Encoding utf8

# 初始化任务
Write-Host '[2/4] 正在冻结输入、分析 C1 安装区域并建立 C2 验证协议'
$frozen = python $main freeze $session --source "$run/source" --contract "$run/contract.json"
if ($LASTEXITCODE -ne 0) { throw "会话冻结失败 $frozen" }
$anchor = ($frozen | ConvertFrom-Json).anchor
if (-not $anchor) { throw '未取得会话 anchor。' }
$anchor | Set-Content "$run/anchor.txt" -Encoding ascii
$c1 = Get-Content "$session/seed/synthesis.json" -Raw -Encoding UTF8 | ConvertFrom-Json
$c2 = Get-Content "$session/seed/c2_contract.json" -Raw -Encoding UTF8 | ConvertFrom-Json
$preflight = Get-Content "$session/seed/preflight.json" -Raw -Encoding UTF8 | ConvertFrom-Json
foreach ($group in ($c1.joints | Group-Object state)) {
    Write-Host "[C1] $($group.Name) · $($group.Count) 个关节 · $($group.Group.joint -join ', ')"
}
Write-Host "[预检] $($preflight.status) · 联动姿态 $($preflight.coupled_samples.scissor_lift) 个"
if ($c2.unavailable) { throw "C2 验证协议不可用 $($c2.unavailable)" }
Write-Host "[C2] 驱动 $($c2.mechanisms[0].driver) · 观测 $($c2.mechanisms[0].outputs -join ', ')"
if ($PrepareOnly) {
    Write-Host '离线准备完成，未调用 Codex。'
    return
}

# 启动 ArtiAgent
$prompt = '将虚拟关节转换为可装配、可运动的实体机构，通过手轮驱动剪叉台升降，自动迭代修订并完成最终验证。'
Write-Host '[3/4] 启动 Codex Agent，开始建模、编译和验证。本阶段使用 Codex 额度。'
$previousPreset = $env:ARTIAGENT_BAMBU_PRESET
try {
    $env:ARTIAGENT_BAMBU_PRESET = 'a1-pla'
    $json = python -u $main generate $session $anchor --progress $prompt
    $code = $LASTEXITCODE
} finally {
    $env:ARTIAGENT_BAMBU_PRESET = $previousPreset
}
if (-not $json) { throw "未收到生成结果，请检查 $session 下的日志。" }
$json | Set-Content "$run/result.json" -Encoding UTF8
$result = $json | ConvertFrom-Json
if ($result.error) { throw $result.error }
if ($result.reason) { Write-Warning $result.reason }
if ($result.evidence) {
    $ev = $result.evidence
    Write-Host "[C2] 当前版本已复验 $($ev.current_verification) · 自动检查 $($ev.automatic_checks) · 独立验证 $($ev.independent_c2.status)"
    if ($ev.functional_assessment) { Write-Host "[功能评估] $($ev.functional_assessment.decision)" }
    if ($ev.report) { Write-Host "[报告] $($ev.report)" }
}
if ($result.exports) {
    $files = @($result.exports.files.PSObject.Properties | ForEach-Object { $_.Name })
    Write-Host "[4/4] 已导出 $($files.Count) 个文件 · $($result.exports.directory)"
    if ($files.Count) { Write-Host "[文件] $($files -join ', ')" }
}
Write-Host "[结果] 退出码 $code · $run/result.json"
if ($code -ne 0) { Write-Warning "本轮未通过全部请求的验收或客户端提前结束，请检查结果及 $session 下的日志。" }
exit $code
