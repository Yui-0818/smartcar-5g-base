param(
    [string]$BindHost = "127.0.0.1",
    [int]$Port = 8080,
    [switch]$NoBrowser
)

$ErrorActionPreference = "Stop"
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path

function Test-WebuiPython {
    param([string]$Exe)
    if (-not $Exe) { return $false }
    if (-not (Test-Path $Exe)) { return $false }
    try {
        & $Exe -c "import cv2, numpy, PIL" 2>$null | Out-Null
        return ($LASTEXITCODE -eq 0)
    } catch {
        return $false
    }
}

# 解释器探测顺序：WEBUI_PYTHON > 当前/常见 conda 5Gcar 或 base > PATH 上的 python
$candidates = New-Object System.Collections.Generic.List[string]
if ($env:WEBUI_PYTHON) { $candidates.Add($env:WEBUI_PYTHON) }
$condaRoots = @($env:CONDA_PREFIX, "$env:USERPROFILE\anaconda3", "$env:USERPROFILE\miniconda3",
    "C:\ProgramData\anaconda3", "C:\ProgramData\miniconda3", "D:\Anaconda", "D:\miniconda3", "D:\Anaconda3")
foreach ($root in $condaRoots) {
    if (-not $root) { continue }
    $candidates.Add((Join-Path $root "envs\5Gcar\python.exe"))
    $candidates.Add((Join-Path $root "python.exe"))
}
$pyCmd = Get-Command python -ErrorAction SilentlyContinue
if ($pyCmd) { $candidates.Add($pyCmd.Source) }

$PyExe = $null
$seen = @{}
foreach ($cand in $candidates) {
    if (-not $cand) { continue }
    if ($seen.ContainsKey($cand.ToLower())) { continue }
    $seen[$cand.ToLower()] = $true
    if (Test-WebuiPython $cand) { $PyExe = $cand; break }
}

if (-not $PyExe) {
    Write-Host "[WebUI] 未找到可用的 Python 解释器（需 cv2 / numpy / PIL）。" -ForegroundColor Red
    Write-Host "  方案 A：创建 conda 环境 5Gcar 并安装仓库根目录依赖（conda create -n 5Gcar python=3.11; pip install -r requirements.txt）" -ForegroundColor Yellow
    Write-Host "  方案 B：给现有解释器执行 pip install -r requirements.txt" -ForegroundColor Yellow
    Write-Host "  方案 C：设置环境变量 WEBUI_PYTHON=<python.exe 路径>" -ForegroundColor Yellow
    exit 1
}

Set-Location $RepoRoot
$url = "http://${BindHost}:${Port}/"

function ConvertTo-NormalizedRepoPath {
    param([string]$Path)
    if ([string]::IsNullOrWhiteSpace($Path)) { return "" }
    try {
        return [System.IO.Path]::GetFullPath($Path.Trim()).TrimEnd('\', '/').ToLowerInvariant()
    } catch {
        return $Path.Trim().Replace('/', '\').TrimEnd('\').ToLowerInvariant()
    }
}

# 端口防双开保护：仅当已有实例属于同一 repo_root 时才复用，跨工作树严格拦截报错
$tcp = $null
try {
    $tcp = New-Object System.Net.Sockets.TcpClient
    $ar = $tcp.BeginConnect($BindHost, $Port, $null, $null)
    if ($ar.AsyncWaitHandle.WaitOne(250, $false)) {
        $tcp.EndConnect($ar)
        $resp = $null
        $isWebui = $false
        try {
            $resp = Invoke-RestMethod -Uri "http://${BindHost}:${Port}/api/status" -TimeoutSec 2
            if ($resp -and $resp.ok -eq $true) { $isWebui = $true }
        } catch { }
        if ($isWebui) {
            $runningRoot = ""
            if ($resp.PSObject.Properties['repo_root'] -and $resp.repo_root) {
                $runningRoot = [string]$resp.repo_root
            }
            $normRunning = ConvertTo-NormalizedRepoPath $runningRoot
            $normCurrent = ConvertTo-NormalizedRepoPath $RepoRoot
            if ($normRunning -and ($normRunning -eq $normCurrent)) {
                Write-Host "[WebUI] 检测到同工作树实例正在运行 ($url, repo=$runningRoot)，直接复用以避免双后端冲突。" -ForegroundColor Yellow
                if (-not $NoBrowser) { Start-Process $url }
                exit 0
            }
            $ownerDesc = if ($runningRoot) { $runningRoot } else { "<未上报 repo_root（旧版 WebUI）>" }
            Write-Host "[WebUI] 端口 ${BindHost}:${Port} 已被另一工作树的 WebUI 实例占用，拒绝复用以避免参数/发车串库！" -ForegroundColor Red
            Write-Host "  当前占用端口工作树: $ownerDesc" -ForegroundColor Red
            Write-Host "  当前启动目录工作树: $RepoRoot" -ForegroundColor Red
            Write-Host "  请先关闭占用该端口的旧 WebUI 窗口，或改用其他端口（例如: -Port 8081）。" -ForegroundColor Yellow
            exit 1
        }
        Write-Host "[WebUI] 端口 ${BindHost}:${Port} 已被其他进程占用，请释放端口或改用 -Port。" -ForegroundColor Red
        exit 1
    }
} catch {
} finally {
    if ($tcp) { try { $tcp.Close() } catch { } }
}

Write-Host "[WebUI] 解释器: $PyExe" -ForegroundColor DarkGray
Write-Host "[WebUI] 启动 5G 智能车开源基座控制台 -> $url" -ForegroundColor Cyan

if (-not $NoBrowser) {
    Start-Job -ScriptBlock {
        param($u)
        Start-Sleep -Milliseconds 900
        Start-Process $u
    } -ArgumentList $url | Out-Null
}

& $PyExe -m webui.server --host $BindHost --port $Port
