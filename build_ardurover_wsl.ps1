#Requires -Version 5.1
<#
.SYNOPSIS
    在 WSL Ubuntu 中构建 ardupilot-usv 的 ArduRover 固件（Pixhawk 6C），
    校验产物后按现场刷写流程交接给地面站。

.DESCRIPTION
    对应 docs/current/50_build_update_runbook.md 的 "ArduPilot / Pixhawk 6C" 一节：

        cd /mnt/d/usv_ws/ardupilot-usv
        git submodule update --init --recursive
        ./waf configure --board Pixhawk6C
        ./waf rover
        cp build/Pixhawk6C/bin/ardurover.apj /mnt/d/usv_ws/ardurover.apj

    本脚本不改变上述流程的语义，只是在外面加了四层工程保护：
      1. 前置校验：WSL 发行版、python3/git/arm-none-eabi-gcc、仓库与 waf 是否存在；
      2. 环境隔离：构建只在 WSL 内执行，Windows 侧绝不假定 waf 可用；
      3. 产物校验：解析 APJ 头部（magic / board_id / image_size），
         与 hwdef + board_types.txt 推导出的期望板卡号比对，并跨端校验 sha256；
      4. 现场交接：输出 QGC / Mission Planner 的刷写步骤，不代替人工确认。

    产出（默认）：
      D:\usv_ws\ardurover.apj             刷写用的固件镜像
      D:\usv_ws\ardurover.apj.sha256      镜像哈希（现场留证）
      D:\usv_ws\ardurover.apj.build.json  构建记录（提交号 / 脏文件数 / 哈希）
      覆盖前会把旧的 ardurover.apj 备份为 ardurover.apj.bak-<时间戳>

.PARAMETER CheckOnly
    只校验 Windows 侧与 WSL 侧环境，不执行子模块 / configure / 构建 / 拷贝。
    首次在新机器上使用时建议先用它验证环境。会把所有阻塞项一次列全。

.PARAMETER Clean
    构建前先在 WSL 内执行 ./waf distclean。既有 build/<Board> 目录损坏、
    或曾用其它板卡配置过时使用。

.PARAMETER InstallPrereqs
    在构建前于 WSL 内执行 Tools/environment_install/install-prereqs-ubuntu.sh -y
    （需要 sudo，会修改 WSL 系统包）。

.PARAMETER RunSafetyHostTest
    保留兼容开关（现已默认开启宿主机安全单测；若需跳过请用 -SkipSafetyHostTest）。

.PARAMETER SkipSafetyHostTest
    跳过构建前的 tests/test_usv_sampling_safety.py 检查（不推荐）。

.PARAMETER LaunchFlashingTool
    刷写引导结束时启动检测到的地面站（QGC 或 Mission Planner）。
    默认只打印步骤，不启动任何程序。

.EXAMPLE
    .\build_ardurover_wsl.ps1 -CheckOnly
    仅验证环境。

.EXAMPLE
    .\build_ardurover_wsl.ps1
    完整执行 runbook 四步流程并输出刷写引导。
#>
[CmdletBinding()]
param(
    [string] $Distro,
    [string] $RepoPath,
    [string] $Board = 'Pixhawk6C',
    [string] $Vehicle = 'rover',
    [string] $OutputApj,
    [int]    $Jobs = 0,
    [string] $LogDirectory,
    [switch] $CheckOnly,
    [switch] $Clean,
    [switch] $SkipSubmodules,
    [switch] $SkipConfigure,
    [switch] $InstallPrereqs,
    [switch] $RunSafetyHostTest,
    [switch] $SkipSafetyHostTest,
    [switch] $FixGitOwnership,
    [switch] $LaunchFlashingTool,
    [switch] $NoFlashingGuide,
    [switch] $NoPause
)

$ErrorActionPreference = 'Continue'
$ProgressPreference    = 'SilentlyContinue'

# ---------------------------------------------------------------------------
# 常量与全局状态
# ---------------------------------------------------------------------------

$script:WslExe = $null
$script:LogPath = $null
$script:Stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$script:Pixhawk6CFlashTotal = 1966080   # Pixhawk 6C / STM32H743 的 2MB flash（仅用于提示）

$ErrorCount = 0

# ---------------------------------------------------------------------------
# 日志
# ---------------------------------------------------------------------------

function Write-Log {
    param(
        [Parameter(Mandatory)][string] $Message,
        [ValidateSet('INFO', 'OK', 'WARN', 'FAIL', 'STEP', 'HDR')][string] $Level = 'INFO'
    )
    $color = 'Gray'
    switch ($Level) {
        'OK'   { $color = 'Green' }
        'WARN' { $color = 'Yellow' }
        'FAIL' { $color = 'Red' }
        'STEP' { $color = 'Cyan' }
        'HDR'  { $color = 'DarkCyan' }
    }
    $line = '[{0}] [{1,-4}] {2}' -f (Get-Date -Format 'HH:mm:ss'), $Level, $Message
    Write-Host $line -ForegroundColor $color
    if ($script:LogPath) {
        try { Add-Content -LiteralPath $script:LogPath -Value $line -Encoding UTF8 } catch { }
    }
}

function Write-Header {
    param([string] $Title)
    Write-Host ''
    Write-Host ('-' * 78) -ForegroundColor DarkCyan
    Write-Host ("  $Title") -ForegroundColor Cyan
    Write-Host ('-' * 78) -ForegroundColor DarkCyan
    if ($script:LogPath) {
        try { Add-Content -LiteralPath $script:LogPath -Value ("`n--- $Title ---") -Encoding UTF8 } catch { }
    }
}

function Stop-Script {
    param([string] $Message, [int] $Code = 1)
    Write-Log $Message 'FAIL'
    Write-Log "日志：$script:LogPath" 'INFO'
    exit $Code
}

# 失败时把日志末尾回显到控制台：避免窗口关闭后看不到原因
function Show-LogTail {
    param([int] $Lines = 14)
    if (-not $script:LogPath) { return }
    if (-not (Test-Path -LiteralPath $script:LogPath)) { return }
    $all = @(Get-Content -LiteralPath $script:LogPath -ErrorAction SilentlyContinue)
    if ($all.Count -eq 0) { return }
    Write-Host ''
    Write-Log ("日志末尾 {0} 行：" -f $Lines) 'FAIL'
    foreach ($l in ($all | Select-Object -Last $Lines)) {
        Write-Host ("    " + $l) -ForegroundColor DarkYellow
    }
}

# ---------------------------------------------------------------------------
# WSL 调用封装
# ---------------------------------------------------------------------------

function Get-WslExePath {
    $cmd = Get-Command 'wsl.exe' -ErrorAction SilentlyContinue
    if (-not $cmd) {
        Stop-Script '本机未找到 wsl.exe。请先安装 WSL2 并注册一个 Ubuntu 发行版（wsl --install -d Ubuntu）。'
    }
    return $cmd.Source
}

# 调用 wsl.exe 自身的选项（不加 -- 分隔符），例如 --list --quiet
function Invoke-WslOptions {
    param([string[]] $Arguments)
    $out = & $script:WslExe @Arguments 2>&1
    $code = $LASTEXITCODE
    return [pscustomobject]@{
        Output   = (($out | ForEach-Object { "$_" }) -join "`n")
        ExitCode = $code
    }
}

# 在 WSL 内执行命令：wsl.exe [-d <distro>] -- <argv...>
# 直接传 argv，不经过任何 shell 拼接，避免引号转义问题。
function Invoke-WslCommand {
    param(
        [string]   $TargetDistro,
        [string[]] $Arguments,
        [switch]   $Stream
    )
    $argv = @()
    if ($TargetDistro) { $argv += @('-d', $TargetDistro) }
    $argv += @('--')
    $argv += $Arguments

    if ($Stream) {
        # 实时输出到控制台，同时按 UTF-8 追加到日志。
        # 不用 Tee-Object：PowerShell 5.1 下它会按 UTF-16LE 写文件，与日志其余部分编码不一致。
        if ($script:LogPath) {
            $logFile = $script:LogPath
            & $script:WslExe @argv 2>&1 | ForEach-Object {
                Write-Host "$_"
                try { Add-Content -LiteralPath $logFile -Value "$_" -Encoding UTF8 } catch { }
            }
        } else {
            & $script:WslExe @argv 2>&1 | ForEach-Object { Write-Host "$_" }
        }
        return $LASTEXITCODE
    }

    $out = & $script:WslExe @argv 2>&1
    $code = $LASTEXITCODE
    return [pscustomobject]@{
        Output   = (($out | ForEach-Object { "$_" }) -join "`n")
        ExitCode = $code
    }
}

# wsl.exe 输出 UTF-16LE 片段，需清掉 NUL 与 BOM 后再切行
function ConvertFrom-WslText {
    param([string] $Text)
    if (-not $Text) { return @() }
    $clean = $Text -replace "`0", ''
    $clean = $clean -replace ([char]0xFEFF), ''
    return ($clean -split "`r?`n" | ForEach-Object { $_.Trim() } | Where-Object { $_ })
}

function Resolve-WslDistro {
    param([string] $Requested)
    if ($Requested) {
        $probe = Invoke-WslCommand -TargetDistro $Requested -Arguments @('true')
        if ($probe.ExitCode -ne 0) {
            Stop-Script "指定的 WSL 发行版不可用：$Requested`n$($probe.Output)"
        }
        return $Requested
    }

    $list = Invoke-WslOptions -Arguments @('--list', '--quiet')
    if ($list.ExitCode -ne 0) {
        Stop-Script "wsl.exe --list 执行失败（退出码 $($list.ExitCode)）。`n$($list.Output)`n若 wsl.exe 被本机安全策略禁用，请在允许 wsl.exe 的终端中运行本脚本。"
    }
    $names = ConvertFrom-WslText -Text $list.Output
    if (-not $names -or $names.Count -eq 0) {
        Stop-Script 'WSL 中没有已注册的发行版。请先执行：wsl --install -d Ubuntu'
    }
    $ubuntu = $names | Where-Object { $_ -match '(?i)ubuntu' } | Select-Object -First 1
    if ($ubuntu) {
        Write-Log "自动选择 WSL 发行版：$ubuntu" 'OK'
        return $ubuntu
    }
    $first = $names | Select-Object -First 1
    Write-Log "未发现 Ubuntu 发行版，改用第一个可用发行版：$first" 'WARN'
    Write-Log "本流程按 Ubuntu 验证（依赖 install-prereqs-ubuntu.sh），请确认 $first 兼容。" 'WARN'
    return $first
}

function ConvertTo-WslPath {
    param([string] $WindowsPath, [string] $TargetDistro)
    $probe = Invoke-WslCommand -TargetDistro $TargetDistro -Arguments @('wslpath', '-a', $WindowsPath)
    if ($probe.ExitCode -eq 0) {
        $p = (ConvertFrom-WslText -Text $probe.Output | Select-Object -First 1)
        if ($p -and $p.StartsWith('/')) { return $p }
    }
    # 回退：手工映射驱动器盘符
    $s = $WindowsPath -replace '\\', '/'
    if ($s -match '^([A-Za-z]):(.*)$') {
        return ('/mnt/' + $Matches[1].ToLower() + $Matches[2])
    }
    Stop-Script "无法把 Windows 路径转换为 WSL 路径：$WindowsPath"
}

# ---------------------------------------------------------------------------
# 只读辅助
# ---------------------------------------------------------------------------

function Get-ArtifactBaseName {
    param([string] $VehicleName)
    switch ($VehicleName.ToLower()) {
        'rover'          { return 'ardurover' }
        'copter'         { return 'arducopter' }
        'heli'           { return 'arducopter' }
        'plane'          { return 'arduplane' }
        'sub'            { return 'ardusub' }
        'tracker'        { return 'antennatracker' }
        'antennatracker' { return 'antennatracker' }
        default          { return ('ardu' + $VehicleName.ToLower()) }
    }
}

# 从 hwdef.dat 取 APJ_BOARD_ID 符号，再到 Tools/AP_Bootloader/board_types.txt 查数值。
# 这样板卡号随源码演进，不在脚本里写死。
function Get-ExpectedApjBoardId {
    param([string] $Repo, [string] $BoardName)

    $hwdef = Join-Path $Repo ('libraries/AP_HAL_ChibiOS/hwdef/{0}/hwdef.dat' -f $BoardName)
    if (-not (Test-Path -LiteralPath $hwdef)) {
        Write-Log "未找到板卡定义：$hwdef" 'WARN'
        return $null
    }

    $symbol = $null
    foreach ($line in (Get-Content -LiteralPath $hwdef)) {
        if ($line -match '^\s*APJ_BOARD_ID\s+(\S+)') { $symbol = $Matches[1]; break }
    }
    if (-not $symbol) {
        Write-Log "hwdef.dat 中没有 APJ_BOARD_ID 行：$hwdef" 'WARN'
        return $null
    }
    if ($symbol -match '^\d+$') { return [int] $symbol }

    $table = Join-Path $Repo 'Tools/AP_Bootloader/board_types.txt'
    if (Test-Path -LiteralPath $table) {
        $pattern = '^\s*' + [regex]::Escape($symbol) + '\s+(\d+)'
        foreach ($line in (Get-Content -LiteralPath $table)) {
            if ($line -match $pattern) { return [int] $Matches[1] }
        }
    }
    Write-Log "无法在 board_types.txt 中解析板卡号符号：$symbol" 'WARN'
    return $null
}

function Find-FlashingTool {
    param([string] $Repo)

    $workspace = Split-Path -Parent $Repo
    $qgcCandidates = @()

    $qgcRoot = Join-Path $workspace 'WQ-USV-QGroundControl'
    if (Test-Path -LiteralPath $qgcRoot) {
        # 优先 Release，其次 Debug
        foreach ($sub in @('Release', 'Debug')) {
            $found = @(Get-ChildItem -Path (Join-Path $qgcRoot ('build\*\{0}\QGroundControl.exe' -f $sub)) -ErrorAction SilentlyContinue)
            if ($found.Count -gt 0) { $qgcCandidates += $found; break }
        }
    }
    foreach ($p in @('C:\Program Files\QGroundControl\QGroundControl.exe',
                     'C:\Program Files (x86)\QGroundControl\QGroundControl.exe')) {
        if (Test-Path -LiteralPath $p) { $qgcCandidates += (Get-Item -LiteralPath $p) }
    }

    $mp = $null
    foreach ($p in @('C:\Program Files (x86)\Mission Planner\MissionPlanner.exe',
                     'C:\Program Files\Mission Planner\MissionPlanner.exe')) {
        if (Test-Path -LiteralPath $p) { $mp = Get-Item -LiteralPath $p; break }
    }

    return [pscustomobject]@{
        Qgc = ($qgcCandidates | Sort-Object LastWriteTime -Descending | Select-Object -First 1)
        Mp  = $mp
    }
}

# ---------------------------------------------------------------------------
# 生成的 bash 构建脚本（单引号 here-string：$ 与反引号均按字面处理）
# ---------------------------------------------------------------------------

$BashScriptTemplate = @'
#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# ardupilot-usv ArduRover (Pixhawk 6C) build script.
# GENERATED by build_ardurover_wsl.ps1 - do not edit here, re-run the .ps1.
#
# argv: 1 repo 2 board 3 vehicle 4 artifactBase 5 outApj
#       6 jobs 7 doSubmodules 8 doConfigure 9 doSafetyTest 10 checkOnly 11 doDistclean
# ---------------------------------------------------------------------------
exec 2>&1
set -euo pipefail

REPO="${1:?repo path (WSL form) required}"
BOARD="${2:?board required}"
VEHICLE="${3:?vehicle required}"
ARTIFACT_BASE="${4:?artifact base name required}"
OUT_APJ="${5:?output apj path (WSL form) required}"
JOBS="${6:-0}"
DO_SUBMODULES="${7:-1}"
DO_CONFIGURE="${8:-1}"
DO_SAFETY_TEST="${9:-0}"
CHECK_ONLY="${10:-0}"
DO_DISTCLEAN="${11:-0}"

START_TS=$(date +%s)
# 用"已用时"而非墙钟时间：WSL 与 Windows 的时钟可能相差数十秒，混排会误导排查
elapsed() { local d; d=$(( $(date +%s) - START_TS )); printf '%02d:%02d' $(( d / 60 )) $(( d % 60 )); }
step() { printf '\n##### [+%s] %s\n' "$(elapsed)" "$*"; }
info() { printf '      %s\n' "$*"; }
die()  { printf '\n!!! ERROR: %s\n\n' "$*"; exit 1; }
# 第一行输出；命令不存在或失败时返回 NOT FOUND（不走管道，避免 pipefail + SIGPIPE 误判）
first_line() { local s; if s="$("$@" 2>&1)"; then printf '%s' "${s%%$'\n'*}"; else printf 'NOT FOUND'; fi; }
# 依赖缺失时的统一出口指引
remedy() {
  printf '      补齐方式（在 WSL 内，需要 sudo）：\n'
  printf '        sudo %s/Tools/environment_install/install-prereqs-ubuntu.sh -y\n' "$REPO"
  printf '      或从 Windows 侧重跑：build_ardurover_wsl.cmd -InstallPrereqs\n'
  printf '      若 firmware.ardupilot.org 不可达导致工具链下载失败，可退化为发行版工具链\n'
  printf '      （Ubuntu 24.04 为 13.2，非 ArduPilot 官方 pin 的 10-2020-q4-major）：\n'
  printf '        sudo apt-get install -y gcc-arm-none-eabi\n'
}

step "WSL 环境"
if [ -r /etc/os-release ]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  info "distro  : ${PRETTY_NAME:-unknown}"
fi
info "kernel  : $(uname -srm)"
info "cores   : $(nproc)"
info "bash    : ${BASH_VERSION}"
info "python3 : $(first_line python3 --version)"
info "git     : $(first_line git --version)"
info "g++     : $(first_line g++ --version)"
info "armgcc  : $(first_line arm-none-eabi-gcc --version)"
info "repo    : $REPO"

# 一次列全所有阻塞项，而不是遇到第一个就退出（-CheckOnly 尤其需要）
BLOCKERS=()
NOTES=()
command -v python3 >/dev/null 2>&1 || BLOCKERS+=("缺少 python3")
command -v git     >/dev/null 2>&1 || BLOCKERS+=("缺少 git")
if ! command -v arm-none-eabi-gcc >/dev/null 2>&1; then
  BLOCKERS+=("缺少 arm-none-eabi-gcc。'$BOARD' 是 ChibiOS/STM32 目标，必须用 ARM 交叉工具链编译；主机 gcc/clang 不能替代。")
fi
command -v g++ >/dev/null 2>&1 || NOTES+=("缺少 g++，宿主机编译类检查（如 tests/）可能失败；固件本体不受影响。")

GIT_OK=1
if [ ! -d "$REPO" ]; then
  BLOCKERS+=("仓库路径不存在：$REPO")
  GIT_OK=0
elif [ ! -f "$REPO/waf" ]; then
  BLOCKERS+=("$REPO 下找不到 waf，路径可能不对")
  GIT_OK=0
else
  cd "$REPO"
  if ! git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    GIT_OK=0
    git_err="$(git rev-parse --is-inside-work-tree 2>&1 || true)"
    case "$git_err" in
      *"dubious ownership"*)
        BLOCKERS+=("git 因目录属主问题拒绝操作仓库。修复：git config --global --add safe.directory $REPO") ;;
      *)
        BLOCKERS+=("不是 git 工作树：$REPO") ;;
    esac
  fi
fi

if [ "$GIT_OK" = "1" ]; then
  info "HEAD    : $(git rev-parse --short HEAD)  ($(git rev-parse --abbrev-ref HEAD))"
  # 脏文件计数放到构建记录阶段：本仓库上 git status 实测约 20s+，放在这里会让每次 -CheckOnly 白等
  info "note    : 已跟踪文件的脏计数在构建记录阶段统计"
fi

if [ ${#NOTES[@]} -gt 0 ]; then
  printf '\n'
  for n in "${NOTES[@]}"; do printf 'NOTE: %s\n' "$n"; done
fi

if [ "$CHECK_ONLY" = "1" ]; then
  step "仅检查模式：不执行构建"
  if [ ${#BLOCKERS[@]} -eq 0 ]; then
    info "环境满足构建条件。"
    exit 0
  fi
  printf '\n'
  info "发现 ${#BLOCKERS[@]} 个阻塞项："
  for b in "${BLOCKERS[@]}"; do printf '      - %s\n' "$b"; done
  printf '\n'
  remedy
  exit 10
fi

if [ ${#BLOCKERS[@]} -gt 0 ]; then
  printf '\n'
  printf '!!! 构建条件不满足，共 %s 项，构建尚未开始：\n' "${#BLOCKERS[@]}"
  for b in "${BLOCKERS[@]}"; do printf '!!!   - %s\n' "$b"; done
  printf '!!!\n'
  remedy
  die "环境不满足，构建未开始（原因见上）。"
fi

# drvfs 上 waf 可能没有执行位
if [ -x ./waf ]; then
  WAF=(./waf)
else
  WAF=(python3 ./waf)
  info "waf 无执行位，改用 python3 ./waf"
fi

if [ "$DO_DISTCLEAN" = "1" ]; then
  step "waf distclean（清理既有构建目录）"
  "${WAF[@]}" distclean || info "distclean 返回非零，继续执行（可能本来就没有构建目录）"
fi

if [ "$DO_SUBMODULES" = "1" ]; then
  step "git submodule update --init --recursive"
  git submodule update --init --recursive
else
  step "已跳过子模块更新"
fi

if [ "$DO_SAFETY_TEST" = "1" ]; then
  step "宿主机安全回归 tests/test_usv_sampling_safety.py"
  python3 -B tests/test_usv_sampling_safety.py
else
  info "警告：已指定 -SkipSafetyHostTest，跳过了 tests/test_usv_sampling_safety.py。"
fi

if [ "$DO_CONFIGURE" = "1" ]; then
  step "waf configure --board $BOARD"
  "${WAF[@]}" configure --board "$BOARD"
else
  step "已跳过 configure"
fi

[ -d "build/$BOARD" ] || die "configure 未生成 build/$BOARD，板卡名 '$BOARD' 可能不存在（./waf list_boards 可查看）。"

APJ_SRC="build/$BOARD/bin/${ARTIFACT_BASE}.apj"

step "waf $VEHICLE"
if [ "$JOBS" -gt 0 ] 2>/dev/null; then
  info "并行作业数：$JOBS"
  "${WAF[@]}" "$VEHICLE" -j "$JOBS"
else
  "${WAF[@]}" "$VEHICLE"
fi

step "产物检查"
[ -f "$APJ_SRC" ] || die "构建结束后未找到预期产物：$REPO/$APJ_SRC"
info "源产物 : $APJ_SRC"
info "大小   : $(wc -c < "$APJ_SRC") 字节"
info "时间   : $(date -r "$APJ_SRC" '+%Y-%m-%d %H:%M:%S')"

step "安装固件镜像"
OUT_DIR="$(dirname "$OUT_APJ")"
mkdir -p "$OUT_DIR"
cp -f "$APJ_SRC" "$OUT_APJ"
( cd "$OUT_DIR" && sha256sum "$(basename "$OUT_APJ")" > "$(basename "$OUT_APJ").sha256" )
info "目标   : $OUT_APJ"
cat "$OUT_APJ.sha256"

step "构建记录"
DIRTY_COUNT="$(git status --porcelain | wc -l)"
if [ "$DIRTY_COUNT" -ne 0 ]; then
  printf 'WARN: 仓库存在 %s 条未提交变更（含未跟踪文件），APJ 内嵌的 git_identity 将无法区分未提交改动。\n' "$DIRTY_COUNT"
fi
{
  printf '{\n'
  printf '  "generated_utc": "%s",\n'  "$(date -u '+%Y-%m-%dT%H:%M:%SZ')"
  printf '  "board": "%s",\n'          "$BOARD"
  printf '  "vehicle": "%s",\n'        "$VEHICLE"
  printf '  "artifact": "%s",\n'       "$(basename "$OUT_APJ")"
  printf '  "artifact_sha256": "%s",\n' "$(cut -d' ' -f1 "$OUT_APJ.sha256")"
  printf '  "repo": "%s",\n'           "$REPO"
  printf '  "commit": "%s",\n'         "$(git rev-parse HEAD)"
  printf '  "commit_short": "%s",\n'   "$(git rev-parse --short HEAD)"
  printf '  "branch": "%s",\n'         "$(git rev-parse --abbrev-ref HEAD)"
  printf '  "modified_tracked_paths": %s,\n' "$DIRTY_COUNT"
  printf '  "field_verified": false\n'
  printf '}\n'
} > "$OUT_APJ.build.json"
cat "$OUT_APJ.build.json"

step "构建完成"
'@

# ---------------------------------------------------------------------------
# 刷写引导
# ---------------------------------------------------------------------------

function Show-FlashingGuide {
    param([string] $ApjPath, [string] $BoardName, $BoardId)

    Write-Header '现场刷写引导：Pixhawk 6C'

    Write-Log '注意：docs/current/50_build_update_runbook.md 只写了「生成固件后按现场刷写流程导入 Pixhawk 6C」，' 'WARN'
    Write-Log '      仓库内没有成文的刷写步骤（30_development_requirements.md 把它列为待固化的 P1 缺口）。' 'WARN'
    Write-Log '      以下为标准 ArduPilot .apj 导入路径，工具按本机实际安装情况探测，请现场确认后执行。' 'WARN'
    Write-Host ''

    $tools = Find-FlashingTool -Repo $RepoPath
    if ($tools.Qgc) {
        Write-Log ("检测到 QGroundControl：{0}" -f $tools.Qgc.FullName) 'OK'
    } else {
        Write-Log '未检测到 QGroundControl。' 'INFO'
    }
    if ($tools.Mp) {
        Write-Log ("检测到 Mission Planner：{0}" -f $tools.Mp.FullName) 'OK'
    } else {
        Write-Log '未检测到 Mission Planner。' 'INFO'
    }

    Write-Host ''
    Write-Log '── 刷写前（安全） ──' 'HDR'
    Write-Log '1. 停止采样任务与执行器，载具上架/固定，按现场规程隔离动力。'
    Write-Log '2. 保留上一整套产物与参数（本次已自动备份为 .bak-<时间戳>）。'
    Write-Log '3. runbook 的 safety1 成套要求：飞控与 ROS/QGC/DetFirmware 必须成套匹配，'
    Write-Log '   不得只更新飞控（超时 HOLD 与 USV_FAIL 语义需同版本）。'
    Write-Host ''
    Write-Log '── 方式 A：QGroundControl（本工作区主用地面站） ──' 'HDR'
    Write-Log '1. 打开 QGC，先不要连接飞控。'
    Write-Log '2. 进入 车辆设置 Vehicle Setup -> 固件 Firmware。'
    Write-Log '3. 点击 “Custom firmware file...” / “自定义固件文件…”。'
    Write-Log ("4. 选择：" + $ApjPath)
    Write-Log '5. 按提示用 USB 直连飞控（避免 USB Hub），QGC 会自动让飞控进入 bootloader 并写入。'
    Write-Log '6. 刷写过程中不要拔线、不要断电；保持飞控静止。'
    Write-Log '7. 进度完成、飞控自动重启后，重新连接飞控。'
    Write-Host ''
    Write-Log '── 方式 B：Mission Planner（备选） ──' 'HDR'
    Write-Log '1. 打开 Mission Planner -> SETUP / 设置 -> Install Firmware / 安装固件。'
    Write-Log '2. 选择 “Load custom firmware” / 加载自定义固件。'
    Write-Log ("3. 选择：" + $ApjPath + '，然后 USB 连接飞控完成刷写。')
    Write-Host ''
    Write-Log '── 刷写后校验 ──' 'HDR'
    Write-Log ("1. 确认板卡标识 board_id={0}（{1}）、固件类型 ArduRover。" -f $BoardId, $BoardName)
    if ($tools.Qgc) {
        Write-Log '2. QGC 中查看 设置 -> 常规/固件 版本信息，与 ardurover.apj.build.json 的 commit 对应。'
    } else {
        Write-Log '2. 连接地面站查看固件版本，与 ardurover.apj.build.json 的 commit 对应。'
    }
    Write-Log '3. 核对关键参数与安全语义（超时 HOLD、USV_FAIL、组件 191 载荷字段）。'
    Write-Log '4. 台架验证通过前，不要视其为完成现场验收。'
    Write-Host ''

    if ($LaunchFlashingTool) {
        $exe = $null
        $label = $null
        if ($tools.Qgc) { $exe = $tools.Qgc.FullName; $label = 'QGroundControl' }
        elseif ($tools.Mp) { $exe = $tools.Mp.FullName; $label = 'Mission Planner' }
        if ($exe) {
            Write-Log "按 -LaunchFlashingTool 启动 $label ..." 'INFO'
            Start-Process -FilePath $exe | Out-Null
        } else {
            Write-Log '没有可启动的地面站，请手动打开 QGC 或 Mission Planner。' 'WARN'
        }
    } else {
        Write-Log '（如需自动打开地面站，加 -LaunchFlashingTool。）' 'INFO'
    }
}

# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------

Write-Header 'ardupilot-usv / ArduRover / Pixhawk 6C - WSL 构建'

# --- 日志路径 -------------------------------------------------------------
if (-not $LogDirectory) {
    $LogDirectory = Join-Path $env:LOCALAPPDATA 'USV-Firmware-Build\logs'
}
if (-not (Test-Path -LiteralPath $LogDirectory)) {
    New-Item -ItemType Directory -Path $LogDirectory -Force | Out-Null
}
$script:LogPath = Join-Path $LogDirectory ("ardurover-{0}.log" -f $script:Stamp)

# WSL 侧输出是 UTF-8。控制台若不是 UTF-8，中文会显示成乱码（.cmd 启动器已做 chcp 65001）。
try {
    $encName = [Console]::OutputEncoding.WebName
    if ($encName -ne 'utf-8') {
        Write-Log "当前控制台编码为 $encName，WSL 返回的中文可能显示为乱码。建议用 build_ardurover_wsl.cmd 启动。" 'WARN'
    }
} catch { }

# --- 仓库路径 -------------------------------------------------------------
if (-not $RepoPath) {
    if ($PSScriptRoot -and (Test-Path -LiteralPath (Join-Path $PSScriptRoot 'waf'))) {
        $RepoPath = $PSScriptRoot
    } else {
        $RepoPath = 'D:\usv_ws\ardupilot-usv'
    }
}
if (-not (Test-Path -LiteralPath $RepoPath)) {
    Stop-Script "仓库路径不存在：$RepoPath"
}
$RepoPath = (Resolve-Path -LiteralPath $RepoPath).Path
if (-not (Test-Path -LiteralPath (Join-Path $RepoPath 'waf'))) {
    Stop-Script "该目录下没有 waf，不像 ardupilot-usv 仓库根：$RepoPath"
}

# --- 输出路径 -------------------------------------------------------------
if (-not $OutputApj) {
    $OutputApj = Join-Path (Split-Path -Parent $RepoPath) 'ardurover.apj'
}
$OutputApj = [System.IO.Path]::GetFullPath($OutputApj)

$ArtifactBase = Get-ArtifactBaseName -VehicleName $Vehicle
$ArtifactPath = Join-Path $RepoPath ('build\{0}\bin\{1}.apj' -f $Board, $ArtifactBase)

Write-Log "仓库    : $RepoPath"
Write-Log "板卡    : $Board"
Write-Log "车型    : $Vehicle"
Write-Log "固件输出: $OutputApj"
Write-Log "日志    : $script:LogPath"
if ($CheckOnly) { Write-Log '模式    : 仅检查环境（不构建）' 'WARN' }

# --- 阶段 1：Windows 侧前置校验 ------------------------------------------
Write-Header '阶段 1/5  Windows 侧前置校验'

$script:WslExe = Get-WslExePath
Write-Log "wsl.exe : $script:WslExe" 'OK'

# 明确声明：不在 Windows 侧调用 waf
Write-Log 'waf 构建只在 WSL 内执行；本脚本不会在 Windows/PowerShell 中调用 waf。' 'INFO'

$Distro = Resolve-WslDistro -Requested $Distro

$RepoWsl = ConvertTo-WslPath -WindowsPath $RepoPath -TargetDistro $Distro
$OutApjWsl = ConvertTo-WslPath -WindowsPath $OutputApj -TargetDistro $Distro
Write-Log "WSL 仓库路径  : $RepoWsl" 'OK'
Write-Log "WSL 固件路径  : $OutApjWsl" 'OK'

# 记录构建前状态，用于识别“产物未更新”
$preArtifact = $null
if (Test-Path -LiteralPath $ArtifactPath) {
    $preArtifact = Get-Item -LiteralPath $ArtifactPath
    Write-Log ("构建前既有产物: {0} 字节, {1}" -f $preArtifact.Length, $preArtifact.LastWriteTime) 'INFO'
} else {
    Write-Log '构建前没有既有产物（首次构建）。' 'INFO'
}

# 备份上一版固件（runbook：保留上一整套产物）
$BackupPath = $null
if ((-not $CheckOnly) -and (Test-Path -LiteralPath $OutputApj)) {
    $BackupPath = '{0}.bak-{1}' -f $OutputApj, $script:Stamp
    Copy-Item -LiteralPath $OutputApj -Destination $BackupPath -Force
    Write-Log ("已备份上一版固件 -> {0}" -f $BackupPath) 'OK'
}

# --- 阶段 2：可选的 WSL 依赖与 git 属主修复 ------------------------------
if ($InstallPrereqs -or $FixGitOwnership) {
    Write-Header '阶段 2/5  WSL 侧可选准备'
}

if ($FixGitOwnership) {
    $r = Invoke-WslCommand -TargetDistro $Distro -Arguments @('git', 'config', '--global', '--add', 'safe.directory', $RepoWsl)
    if ($r.ExitCode -eq 0) {
        Write-Log "已加入 git safe.directory：$RepoWsl" 'OK'
    } else {
        Write-Log "写入 safe.directory 失败：$($r.Output)" 'WARN'
    }
}

if ($InstallPrereqs) {
    if ($CheckOnly) {
        Write-Log '-CheckOnly 与 -InstallPrereqs 同时给出时，仍会执行依赖安装。' 'WARN'
    }
    $prereqWsl = $RepoWsl + '/Tools/environment_install/install-prereqs-ubuntu.sh'
    Write-Log "在 WSL 内安装构建依赖（需要 sudo 密码）: $prereqWsl -y" 'WARN'
    $code = Invoke-WslCommand -TargetDistro $Distro -Stream -Arguments @('sudo', 'bash', $prereqWsl, '-y')
    if ($code -eq 0) {
        Write-Log '依赖安装完成。' 'OK'
    } else {
        Write-Log "依赖安装返回 $code。可手动在 WSL 内执行：sudo $prereqWsl -y" 'WARN'
    }

    # 安装后立即用登录 shell 验证工具链是否可见（PATH 由安装脚本写入 ~/.profile）
    $probe = Invoke-WslCommand -TargetDistro $Distro -Arguments @('bash', '-l', '-c',
        'if command -v arm-none-eabi-gcc >/dev/null 2>&1; then arm-none-eabi-gcc -dumpversion; else echo NOT_FOUND; fi')
    $ver = (ConvertFrom-WslText -Text $probe.Output | Select-Object -First 1)
    if ($ver -and $ver -ne 'NOT_FOUND') {
        Write-Log "arm-none-eabi-gcc 已可用（版本 $ver）。" 'OK'
    } else {
        Write-Log 'arm-none-eabi-gcc 仍不可见。该工具链的 PATH 由安装脚本写入 ~/.profile，' 'WARN'
        Write-Log '请检查安装脚本输出是否有报错；必要时在 WSL 内执行 source ~/.profile 后重试。' 'WARN'
    }
}

# --- 阶段 3：生成并执行 WSL 构建脚本 -------------------------------------
Write-Header '阶段 3/5  在 WSL 内执行构建流程'

$BashScript = $BashScriptTemplate -replace "`r`n", "`n"
$BashScript = $BashScript -replace "`r", "`n"
if (-not $BashScript.EndsWith("`n")) { $BashScript += "`n" }

$bashWinPath = Join-Path $env:TEMP ('ardurover-build-{0}.sh' -f $script:Stamp)
[System.IO.File]::WriteAllText($bashWinPath, $BashScript, (New-Object System.Text.UTF8Encoding($false)))
Write-Log "已生成构建脚本: $bashWinPath"

$bashWslPath = ConvertTo-WslPath -WindowsPath $bashWinPath -TargetDistro $Distro
Write-Log "WSL 内路径    : $bashWslPath"

$buildArgs = @(
    'bash', '-l', $bashWslPath,
    $RepoWsl,
    $Board,
    $Vehicle,
    $ArtifactBase,
    $OutApjWsl,
    "$Jobs",
    $(if ($SkipSubmodules) { '0' } else { '1' }),
    $(if ($SkipConfigure)  { '0' } else { '1' }),
    $(if ($SkipSafetyHostTest -and -not $RunSafetyHostTest) { '0' } else { '1' }),
    $(if ($CheckOnly) { '1' } else { '0' }),
    $(if ($Clean) { '1' } else { '0' })
)

Write-Log ('即将执行: wsl -d {0} -- bash <script> {1} {2} {3} {4}' -f $Distro, $RepoWsl, $Board, $Vehicle, $ArtifactBase) 'INFO'

$buildExit = Invoke-WslCommand -TargetDistro $Distro -Stream -Arguments $buildArgs

if ($buildExit -eq 10) {
    # WSL 侧约定的"仅检查模式发现问题"退出码
    Write-Host ''
    Write-Log '环境检查结果：存在阻塞项，构建未开始，未生成任何固件。' 'FAIL'
    Write-Log '补齐依赖后重跑：build_ardurover_wsl.cmd -InstallPrereqs' 'WARN'
    Stop-Script '环境不满足构建条件。' 10
}

if ($buildExit -ne 0) {
    Show-LogTail
    Write-Host ''
    Write-Log "构建失败。常见原因与对应参数：" 'FAIL'
    Write-Log '  缺少 ARM 工具链      -> -InstallPrereqs' 'INFO'
    Write-Log '  git 属主问题         -> -FixGitOwnership' 'INFO'
    Write-Log '  build 目录损坏/串板  -> -Clean' 'INFO'
    Write-Log '  不需要重新 configure -> -SkipConfigure' 'INFO'
    Stop-Script "WSL 内构建流程失败（退出码 $buildExit）。" $buildExit
}
Write-Log 'WSL 内构建流程退出码 0。' 'OK'

# --- 阶段 4：产物校验 -----------------------------------------------------
Write-Header '阶段 4/5  固件镜像校验'

if ($CheckOnly) {
    Write-Log '仅检查模式：跳过产物校验与刷写引导。' 'WARN'
    Write-Log '环境校验通过。可去掉 -CheckOnly 执行完整构建。' 'OK'
    exit 0
}

if (-not (Test-Path -LiteralPath $OutputApj)) {
    Stop-Script "目标固件不存在：$OutputApj"
}

$problems = @()

# 4.1 跨端完整性：WSL 与 Windows 两侧 sha256 必须一致
$shaFile = $OutputApj + '.sha256'
$winHash = (Get-FileHash -LiteralPath $OutputApj -Algorithm SHA256).Hash.ToLower()
if (Test-Path -LiteralPath $shaFile) {
    $wslHash = ((Get-Content -LiteralPath $shaFile -Raw) -split '\s+')[0].Trim().ToLower()
    if ($wslHash -eq $winHash) {
        Write-Log "sha256 跨端一致: $winHash" 'OK'
    } else {
        $problems += "sha256 不一致：WSL=$wslHash / Windows=$winHash（拷贝或文件系统异常）"
    }
} else {
    Write-Log "未找到哈希文件 $shaFile，跳过跨端比对。" 'WARN'
}

# 4.2 APJ 头部校验
$apj = $null
try {
    $apj = [System.IO.File]::ReadAllText($OutputApj) | ConvertFrom-Json
} catch {
    $problems += "固件不是合法 JSON/APJ：$($_.Exception.Message)"
}

$expectedBoardId = Get-ExpectedApjBoardId -Repo $RepoPath -Board $Board

if ($apj) {
    Write-Log ("APJ 头部: magic={0} board_id={1} version={2} summary={3}" -f $apj.magic, $apj.board_id, $apj.version, $apj.summary)
    Write-Log ("          镜像 {0} 字节 / flash {1} 字节 / 上限 {2} 字节" -f $apj.image_size, $apj.flash_total, $apj.image_maxsize)

    if ($apj.magic -ne 'APJFWv1') {
        $problems += "magic='$($apj.magic)'，期望 'APJFWv1'"
    }
    if ($null -ne $expectedBoardId) {
        if ([int] $apj.board_id -ne $expectedBoardId) {
            $problems += "board_id=$($apj.board_id)，期望 $expectedBoardId（$Board）。这份固件不是 $Board 的镜像，禁止刷写。"
        } else {
            Write-Log "board_id 与 $Board 期望值一致（$expectedBoardId）。" 'OK'
        }
    } else {
        Write-Log '无法从源码推导期望 board_id，跳过比对。' 'WARN'
    }
    if ([int] $apj.image_size -le 0) {
        $problems += 'image_size 为 0'
    }
    if ($apj.image_maxsize -and ([int] $apj.image_size -gt [int] $apj.image_maxsize)) {
        $problems += "镜像 $($apj.image_size) 字节超过 flash 上限 $($apj.image_maxsize) 字节"
    }
    if ([int] $apj.flash_total -ne $script:Pixhawk6CFlashTotal) {
        Write-Log ("flash_total=$($apj.flash_total)，与 Pixhawk 6C 预期的 $($script:Pixhawk6CFlashTotal) 不同，请确认载具型号。") 'WARN'
    }
}

# 4.3 产物是否真的被重新生成
if ($preArtifact) {
    $postArtifact = Get-Item -LiteralPath $ArtifactPath
    if ($postArtifact.LastWriteTime -le $preArtifact.LastWriteTime) {
        Write-Log '构建产物时间戳未推进：本次构建可能没有重新链接（源码无变化时属正常），也可能是上游步骤被跳过。' 'WARN'
        Write-Log '请确认 ardupilot-usv 源码已提交/变更后再进入现场刷写，避免刷到旧固件。' 'WARN'
    } else {
        Write-Log '产物已重新生成（时间戳已推进）。' 'OK'
    }
}

if ($problems.Count -gt 0) {
    Write-Host ''
    foreach ($p in $problems) { Write-Log "校验失败：$p" 'FAIL' }
    Stop-Script '固件镜像校验未通过，已中止，未进入刷写环节。'
}

Write-Log ('固件校验通过：{0}（{1} 字节）' -f $OutputApj, (Get-Item -LiteralPath $OutputApj).Length) 'OK'
Write-Log '提示：这不是现场/台架验收，只证明镜像与板卡目标匹配。' 'WARN'

# --- 阶段 5：刷写引导 -----------------------------------------------------
Write-Header '阶段 5/5  现场刷写交接'

if ($NoFlashingGuide) {
    Write-Log '已指定 -NoFlashingGuide，跳过刷写引导。' 'WARN'
} else {
    $bid = $null
    if ($null -ne $expectedBoardId) { $bid = $expectedBoardId }
    Show-FlashingGuide -ApjPath $OutputApj -BoardName $Board -BoardId $bid
}

Write-Host ''
Write-Log ('完成。镜像 {0} / 哈希 {1} / 记录 {2}' -f $OutputApj, $shaFile, ($OutputApj + '.build.json')) 'OK'
if ($BackupPath) { Write-Log "上一版已备份: $BackupPath" 'OK' }
Write-Log "完整日志: $script:LogPath"
exit 0
