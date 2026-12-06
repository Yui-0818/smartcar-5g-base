<#
.SYNOPSIS
    车端连接工具：自动发现车端 IPv4 → 离线传输 / 远端执行 / 交互登录。

.DESCRIPTION
    本脚本把「车端 IP 随现场热点 DHCP 变化」这件事封装掉：调用方不再需要知道 IP，
    也不再需要向任何人索取 IP。发现算法三级递进 + 统一身份校验：

      L1  ARP + 树莓派 OUI   —— 枚举本机所有直连 IPv4 网段，解析 arp -a，按网卡 MAC 前缀匹配
      L2  mDNS               —— Resolve-DnsName pi.local -Type A（重试 3 次，只取 IPv4）
      L3  TCP:22 端口扫描    —— 每个直连网段并发探测 22 端口，单点超时 1.5s

    任何候选都必须通过统一校验：能建 TCP:22 且首行 SSH banner 匹配 Debian OpenSSH。
    校验不通过一律丢弃；多候选且无法唯一确定时**不猜**，打印候选清单并非 0 退出。

    凭据一律从本地未入库文件 ~\.env.car 读取，绝不打印、绝不写盘。

.PARAMETER Command
    子命令：

      ip                  仅执行发现并打印车端 IPv4（机器可读，只输出一行 IP）
      check               连通性 + 身份自检（hostname / IP / OS / kernel / 当前用户）
      run <command>       在车端执行一条命令，回显输出与退出码
      script <local.sh>   上传本地 .sh 并在车端执行（走 LF 文件 + cmd /c 重定向 bash -s）
      put <local> <remote>   scp 上传（部署 / 烧录）
      get <remote> <local>   scp 下载
      shell               交互式 SSH
      ssh [args...]       其余参数原样透传给 ssh

.PARAMETER CarIp
    显式指定车端 IPv4，跳过自动发现（发现多候选时按提示使用）。

.PARAMETER IdentityFile
    显式指定 SSH 私钥路径。省略时自动探测 $env:USERPROFILE\.ssh\id_ed25519_car。

.EXAMPLE
    pwsh -File .\scripts\car\car.ps1 ip
.EXAMPLE
    pwsh -File .\scripts\car\car.ps1 run 'hostname -I; uname -sm'
.EXAMPLE
    pwsh -File .\scripts\car\car.ps1 script .\scripts\car\tests\smoke.sh
.EXAMPLE
    pwsh -File .\scripts\car\car.ps1 put .\dist\app /tmp/deploy/app

.NOTES
    本文件属入库文件：不得出现车端 IP 字面量、SSID、口令、本机绝对路径。
    认证优先级：① SSH 密钥 ② sshpass ③ 交互式 ssh。
#>

[CmdletBinding()]
param(
    [Parameter(Position = 0)]
    [string]$Command,

    [Parameter(Position = 1, ValueFromRemainingArguments = $true)]
    [string[]]$Arguments = @(),

    [string]$CarIp,

    [string]$IdentityFile,

    [int]$ScanTimeoutMs = 1500,

    [int]$BannerTimeoutMs = 2500,

    <#
      调试用：裁剪自动发现的来源（位掩码）1=L1 arp+oui，2=L2 mdns，4=L3 scan22。
      默认 7 全开。故障注入测试用它证明各路径彼此独立（例：-Sources 5 即完全禁用 mDNS）。
    #>
    [ValidateRange(1, 7)]
    [int]$Sources = 7,

    [switch]$Help
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# ======================================================================
# 常量（仅协议/身份特征，不含任何现场地址）
# ======================================================================
$script:ConEnvFile = '.env.car'

# 发现过程说明的输出目的地：$false = 控制台（Write-Host）；$true = stderr。
# `ip` 子命令会置为 $true，保证 stdout 只有 IP 一行，可被管道安全消费。
$script:InfoToStderr = $false

# 树莓派基金会 OUI 前缀（大写、冒号分隔；匹配时统一归一化为小写中划线风格）
$script:RpiOuiPrefixes = @(
    '2c:cf:67',
    'b8:27:eb',
    'dc:a6:32',
    'e4:5f:01',
    'd8:3a:dd',
    '28:cd:c1'
)

# 车端 SSH banner 特征（Debian 发行版标识；OpenSSH 版本号随之升级不受影响）
$script:SshBannerPattern = '^SSH-2\.0-OpenSSH_.*Debian'

# mDNS 主机名（局域网组播名，非现场地址）
$script:MdnsHostName = 'pi.local'

# 本脚本自定义退出码
$script:ExitOk = 0
$script:ExitUsage = 2
$script:ExitEnv = 3
$script:ExitNotFound = 4
$script:ExitAmbiguous = 5
$script:ExitUnreachable = 6
$script:ExitDependency = 7

# ======================================================================
# 输出与小工具
# ======================================================================
function Write-CarInfo {
    param([string]$Message)
    if ($script:InfoToStderr) { [Console]::Error.WriteLine($Message) } else { Write-Host $Message }
}

function Write-CarWarn { param([string]$Message) Write-Host "[警告] $Message" -ForegroundColor Yellow }

function Write-CarError { param([string]$Message) Write-Host "[错误] $Message" -ForegroundColor Red }

function Get-NormalizedMac {
    param([string]$Mac)
    if ([string]::IsNullOrWhiteSpace($Mac)) { return '' }
    $hex = ($Mac -replace '[^0-9A-Fa-f]', '')
    if ($hex.Length -ne 12) { return '' }
    return (($hex -split '(.{2})' | Where-Object { $_ -ne '' }) -join ':').ToLowerInvariant()
}

function Test-WindowsBinary {
    <# 动态查找外部命令，不硬编码任何本机绝对路径 #>
    param([Parameter(Mandatory)][string]$Name)
    return [bool](Get-Command -Name $Name -ErrorAction SilentlyContinue)
}

function Get-CommandPath {
    param([Parameter(Mandatory)][string]$Name)
    $c = Get-Command -Name $Name -ErrorAction SilentlyContinue
    if ($c) {
        if ($c.PSObject.Properties['Source'] -and $c.Source) { return $c.Source }
        if ($c.PSObject.Properties['Definition'] -and $c.Definition) { return $c.Definition }
    }
    return $null
}

function Test-CmdSafePath {
    <# cmd.exe 重定向安全路径：不含空格与 cmd 元字符 #>
    param([Parameter(Mandatory)][string]$Path)
    return -not ($Path -match '[ &|<>^%!"()]')
}

if (-not ('CarTool.NativePath' -as [type])) {
    Add-Type -Namespace CarTool -Name NativePath -MemberDefinition @'
[DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
public static extern uint GetShortPathNameW(string lpszLongPath, System.Text.StringBuilder lpszShortPath, uint cchBuffer);
'@
}

function Get-ShortPath {
    <#
      取 Windows 8.3 短路径。用途：cmd.exe 的 /c 在命令串里出现 `<` 重定向时会吞掉首尾引号，
      导致带引号的可执行文件路径被拼成「引号套引号」而报「不是内部或外部命令」。
      改成不带空格、不带引号的短路径即可绕过。取不到短名时原样返回。
    #>
    param([Parameter(Mandatory)][string]$Path)
    if (-not ($Path -match ' ')) { return $Path }
    try {
        $sb = New-Object System.Text.StringBuilder 1024
        $n = [CarTool.NativePath]::GetShortPathNameW($Path, $sb, 1024)
        if ($n -eq 0 -or $sb.Length -eq 0) { return $Path }
        return $sb.ToString()
    } catch {
        return $Path
    }
}

function ConvertTo-CmdArg {
    <# 按 cmd.exe 规则拼接命令行参数：无空格裸露，有空格才加引号。 #>
    param([Parameter(Mandatory)][string]$Value)
    if ($Value -match ' ') { return '"' + $Value + '"' }
    return $Value
}

function ConvertTo-Win32Arg {
    <#
      按 Windows CreateProcess / CommandLineToArgvW 规则转义单个参数。
      Windows PowerShell 5.1 (.NET Framework 4.x) 的 ProcessStartInfo 没有 ArgumentList，
      必须拼成安全的 Arguments 字符串。
    #>
    param([AllowEmptyString()][string]$Value = '')
    if ([string]::IsNullOrEmpty($Value)) { return '""' }
    if ($Value -notmatch '[\s"]') { return $Value }
    $escaped = [regex]::Replace($Value, '(\\*)"', '$1$1\"')
    $escaped = [regex]::Replace($escaped, '(\\+)$', '$1$1')
    return '"' + $escaped + '"'
}

function Set-ProcessStartInfoArguments {
    <#
      兼容 PowerShell 7+ (.NET Core ArgumentList) 与 Windows PowerShell 5.1 (.NET Framework Arguments)。
    #>
    param(
        [Parameter(Mandatory)][System.Diagnostics.ProcessStartInfo]$StartInfo,
        [AllowEmptyCollection()][string[]]$ArgumentList = @()
    )
    if ($null -eq $ArgumentList) { return }
    $argsArr = @($ArgumentList)
    if ($argsArr.Count -eq 0) { return }
    if ($null -ne $StartInfo.PSObject.Properties['ArgumentList']) {
        foreach ($a in $argsArr) { [void]$StartInfo.ArgumentList.Add($a) }
    } else {
        $StartInfo.Arguments = (($argsArr | ForEach-Object { ConvertTo-Win32Arg $_ }) -join ' ')
    }
}

function Test-IPv4Literal {
    param([Parameter(Mandatory)][string]$Value)
    $m = [regex]::Match($Value, '^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$')
    if (-not $m.Success) { return $false }
    for ($i = 1; $i -le 4; $i++) {
        if ([int]$m.Groups[$i].Value -gt 255) { return $false }
    }
    return $true
}

# ======================================================================
# 凭据：解析本地未入库的 .env.car
# ======================================================================
function Get-RepoRoot {
    <#
      定位仓库根：从本脚本所在目录向上找含 .gitignore 的目录。
      不硬编码任何本机路径；找不到时返回 $null。
    #>
    $dir = $PSScriptRoot
    for ($i = 0; $i -lt 8 -and $dir; $i++) {
        if (Test-Path -LiteralPath (Join-Path $dir '.gitignore') -PathType Leaf) { return $dir }
        $parent = Split-Path -Path $dir -Parent
        if (-not $parent -or $parent -eq $dir) { break }
        $dir = $parent
    }
    return $null
}

function Get-NormalizedPath {
    param([string]$Path)
    if ([string]::IsNullOrWhiteSpace($Path)) { return '' }
    try {
        return [System.IO.Path]::GetFullPath($Path.Trim()).TrimEnd('\', '/').ToLowerInvariant()
    } catch {
        return $Path.Trim().Replace('/', '\').TrimEnd('\').ToLowerInvariant()
    }
}

function Get-GitCommonRepoRoot {
    <# 若当前运行于 git worktree，解析主仓库根目录以便回退查找共享 .env.car。 #>
    param([string]$RepoRoot)
    if ([string]::IsNullOrWhiteSpace($RepoRoot)) { return $null }
    $dotGit = Join-Path $RepoRoot '.git'
    if (Test-Path -LiteralPath $dotGit -PathType Leaf) {
        try {
            $firstLine = (Get-Content -LiteralPath $dotGit -TotalCount 1 -Encoding UTF8).Trim()
            if ($firstLine -match '(?i)^gitdir:\s*(.+)$') {
                $rawGitDir = $Matches[1].Trim()
                $gitDir = if ([System.IO.Path]::IsPathRooted($rawGitDir)) {
                    [System.IO.Path]::GetFullPath($rawGitDir)
                } else {
                    [System.IO.Path]::GetFullPath((Join-Path $RepoRoot $rawGitDir))
                }
                $commonDirFile = Join-Path $gitDir 'commondir'
                if (Test-Path -LiteralPath $commonDirFile -PathType Leaf) {
                    $rel = (Get-Content -LiteralPath $commonDirFile -Raw -Encoding UTF8).Trim()
                    if ($rel) {
                        $commonGit = if ([System.IO.Path]::IsPathRooted($rel)) {
                            [System.IO.Path]::GetFullPath($rel)
                        } else {
                            [System.IO.Path]::GetFullPath((Join-Path $gitDir $rel))
                        }
                        return Split-Path -Path $commonGit -Parent
                    }
                }
                $parentDir = Split-Path -Path $gitDir -Parent
                if ($parentDir -and (Split-Path -Path $parentDir -Leaf) -eq 'worktrees') {
                    $grandParent = Split-Path -Path $parentDir -Parent
                    if ($grandParent -and (Split-Path -Path $grandParent -Leaf) -eq '.git') {
                        return Split-Path -Path $grandParent -Parent
                    }
                }
            }
        } catch { }
    }
    $gitCmd = Get-Command -Name 'git' -ErrorAction SilentlyContinue
    if ($gitCmd -and (Test-Path -LiteralPath $dotGit)) {
        try {
            $out = & $gitCmd.Source -C $RepoRoot rev-parse --git-common-dir 2>$null
            if ($LASTEXITCODE -eq 0 -and -not [string]::IsNullOrWhiteSpace($out)) {
                $rawCommon = ([string]$out).Trim()
                $commonGit = if ([System.IO.Path]::IsPathRooted($rawCommon)) {
                    [System.IO.Path]::GetFullPath($rawCommon)
                } else {
                    [System.IO.Path]::GetFullPath((Join-Path $RepoRoot $rawCommon))
                }
                if ((Split-Path -Path $commonGit -Leaf) -eq '.git') {
                    return Split-Path -Path $commonGit -Parent
                }
            }
        } catch { }
    }
    return $null
}

function Get-CarEnv {
    <#
      解析 .env.car 的 KEY=VALUE（去掉首尾引号）。
      查找顺序：① 当前仓库/worktree 根 ② git worktree 主仓库根（--git-common-dir 回退）③ 用户主目录。
      只取 CAR_USER / CAR_WORKDIR（兼容旧 CAR_PASSWORD）；值绝不打印、绝不落盘。
    #>
    $candidates = @()
    $repoRoot = Get-RepoRoot
    if ($repoRoot) {
        $candidates += [pscustomobject]@{ Source = 'worktree'; Path = (Join-Path $repoRoot $script:ConEnvFile) }
        $commonRoot = Get-GitCommonRepoRoot -RepoRoot $repoRoot
        if ($commonRoot -and (Get-NormalizedPath $commonRoot) -ne (Get-NormalizedPath $repoRoot)) {
            $candidates += [pscustomobject]@{ Source = 'common_root'; Path = (Join-Path $commonRoot $script:ConEnvFile) }
        }
    }
    if ($env:USERPROFILE) {
        $candidates += [pscustomobject]@{ Source = 'userprofile'; Path = (Join-Path $env:USERPROFILE $script:ConEnvFile) }
    }

    $path = $null
    $envSource = 'missing'
    foreach ($c in $candidates) {
        if (Test-Path -LiteralPath $c.Path -PathType Leaf) {
            $path = $c.Path
            $envSource = $c.Source
            break
        }
    }

    $result = [ordered]@{ Path = $path; EnvSource = $envSource; User = ''; Password = ''; WorkDir = ''; HasPassword = $false }

    if (-not $path) {
        Write-CarError "未找到本地凭据文件 $($script:ConEnvFile)（已被 .gitignore 的 .env.* 忽略，因此不在仓库里）。"
        Write-CarInfo  '        已查找位置：① 当前仓库根  ② 主仓库根（git worktree 回退）  ③ 用户主目录。'
        Write-CarInfo  '        补救指引：在仓库根新建 .env.car，键名 CAR_SYSTEM / CAR_WORKDIR / CAR_HOST / CAR_USER。'
        Write-CarInfo  '        至少填写 CAR_USER，并确认 SSH 密钥可用；再用 `git check-ignore -v .env.car` 确认它确实被忽略。'
        exit $script:ExitEnv
    }

    foreach ($raw in (Get-Content -LiteralPath $path -Encoding UTF8)) {
        $line = $raw.Trim()
        if ($line -eq '' -or $line.StartsWith('#')) { continue }
        if ($line -notmatch '^\s*([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.*)$') { continue }
        $key = $Matches[1]
        $val = $Matches[2].Trim()
        if ($val.Length -ge 2) {
            if (($val.StartsWith('"') -and $val.EndsWith('"')) -or ($val.StartsWith("'") -and $val.EndsWith("'"))) {
                $val = $val.Substring(1, $val.Length - 2)
            }
        }
        switch ($key) {
            'CAR_USER'     { $result.User = $val }
            'CAR_PASSWORD' { $result.Password = $val }
            'CAR_WORKDIR'  { $result.WorkDir = $val }
        }
    }

    if ([string]::IsNullOrWhiteSpace($result.User)) {
        Write-CarError "凭据文件缺少 CAR_USER 键（$([System.IO.Path]::GetFileName($path))）。"
        exit $script:ExitEnv
    }
    $result.HasPassword = -not [string]::IsNullOrWhiteSpace($result.Password)
    $result.IsRepoRoot = ($envSource -eq 'worktree')
    return [pscustomobject]$result
}

# ======================================================================
# L1：直连网段 + ARP + 树莓派 OUI
# ======================================================================
function Get-DirectNetwork {
    <#
      用 ipconfig 解析本机所有「有 IPv4 地址 + 有子网掩码」的直连网段。
      与语言无关：同时兼容 `IPv4 Address` / `IPv4 地址`、`Subnet Mask` / `子网掩码`，
      并且不依赖 Get-NetIPAddress / CIM（本机实测 CIM 不可用）。
    #>
    $text = (& ipconfig.exe 2>&1 | Out-String)
    $addrMatches = [regex]::Matches($text, '(?im)^[ \t]*(?:IPv4[ \t]+Address|IPv4[ \t]*地址)[^:：]*[:：][ \t]*([0-9]{1,3}(?:\.[0-9]{1,3}){3})')
    $maskMatches = [regex]::Matches($text, '(?im)^[ \t]*(?:Subnet[ \t]+Mask|子网掩码)[^:：]*[:：][ \t]*([0-9]{1,3}(?:\.[0-9]{1,3}){3})')

    $nets = @()
    $count = [Math]::Min($addrMatches.Count, $maskMatches.Count)
    for ($i = 0; $i -lt $count; $i++) {
        $ip = $addrMatches[$i].Groups[1].Value
        $mask = $maskMatches[$i].Groups[1].Value
        if (-not (Test-IPv4Literal $ip)) { continue }
        if (-not (Test-IPv4Literal $mask)) { continue }
        if ($mask -eq '0.0.0.0') { continue }

        $ipBytes = [byte[]]($ip.Split('.') | ForEach-Object { [byte]$_ })
        $maskBytes = [byte[]]($mask.Split('.') | ForEach-Object { [byte]$_ })
        $netBytes = New-Object 'byte[]' 4
        $bcastBytes = New-Object 'byte[]' 4
        $ok = $true
        for ($b = 0; $b -lt 4; $b++) {
            $netBytes[$b] = [byte]($ipBytes[$b] -band $maskBytes[$b])
            $bcastBytes[$b] = [byte]($netBytes[$b] -bor (255 - $maskBytes[$b]))
            # 掩码必须是连续的 1（否则不是有效网段）
        }
        $netInt = [uint32]($netBytes[0] -shl 24 -bor $netBytes[1] -shl 16 -bor $netBytes[2] -shl 8 -bor $netBytes[3])
        $maskInt = [uint32]($maskBytes[0] -shl 24 -bor $maskBytes[1] -shl 16 -bor $maskBytes[2] -shl 8 -bor $maskBytes[3])
        $inv = -bnot $maskInt
        if ((($inv + 1) -band $inv) -ne 0) { continue }   # 非连续掩码，丢弃
        $bcastInt = [uint32]($bcastBytes[0] -shl 24 -bor $bcastBytes[1] -shl 16 -bor $bcastBytes[2] -shl 8 -bor $bcastBytes[3])
        $size = [int64]$bcastInt - [int64]$netInt - 1
        if ($size -lt 1) { continue }
        if (-not $ok) { continue }

        $nets += [pscustomobject]@{
            LocalIp   = $ip
            Mask      = $mask
            Network   = ($netBytes -join '.')
            Broadcast = ($bcastBytes -join '.')
            PrefixLen = ($mask.Split('.') | ForEach-Object { [Convert]::ToString([int]$_, 2).ToCharArray() | Where-Object { $_ -eq '1' } } | Measure-Object).Count
            HostCount = $size
        }
    }
    return $nets
}

function Get-ArpTable {
    <# 解析 arp -a：接口行 + 条目行。车端条目在 ICS 下类型是 static，不得按类型过滤。 #>
    $text = (& arp.exe -a 2>&1 | Out-String)
    $rows = @()
    $currentIf = ''
    foreach ($line in ($text -split "`r?`n")) {
        if ($line -match '^\s*(?:Interface|接口)\s*[:：]\s*([0-9]{1,3}(?:\.[0-9]{1,3}){3})') {
            $currentIf = $Matches[1]
            continue
        }
        $m = [regex]::Match($line, '^\s*([0-9]{1,3}(?:\.[0-9]{1,3}){3})\s+([0-9A-Fa-f]{2}(?:-[0-9A-Fa-f]{2}){5})\s+(\S+)')
        if ($m.Success) {
            $rows += [pscustomobject]@{
                InterfaceIp = $currentIf
                Ip          = $m.Groups[1].Value
                Mac         = (Get-NormalizedMac $m.Groups[2].Value)
                Type        = $m.Groups[3].Value
            }
        }
    }
    return $rows
}

function Invoke-ArpPrime {
    <#
      可选的 ARP 缓存预热：对每个直连网段的广播地址发 1 个 ICMP 包（不等待回包）。
      失败的 ping 属正常现象（广播地址通常不可达），因此输出一律丢弃、异常一律吞掉，
      且整体不阻塞主流程 —— ARP 缓存命中与否由 L1/L3 兜底。
    #>
    $nets = @(Get-DirectNetwork)
    foreach ($n in $nets) {
        try {
            Start-Process -FilePath 'ping.exe' `
                -ArgumentList @('-n', '1', '-w', '300', $n.Broadcast) `
                -WindowStyle Hidden -ErrorAction SilentlyContinue | Out-Null
        } catch { }
    }
}

function Get-ArpCandidate {
    <# L1：ARP + 树莓派 OUI。只接受落在本机直连网段内的条目。 #>
    $nets = @(Get-DirectNetwork)
    if ($nets.Count -eq 0) { return @() }

    $arp = @(Get-ArpTable)
    $found = @()
    foreach ($row in $arp) {
        if ([string]::IsNullOrWhiteSpace($row.Mac)) { continue }
        $oui = ($row.Mac -split ':')[0..2] -join ':'
        if ($script:RpiOuiPrefixes -notcontains $oui) { continue }

        # 必须落在某个直连网段内
        $inNet = $false
        foreach ($n in $nets) {
            $hostIp = $row.Ip
            if (-not (Test-IPv4Literal $hostIp)) { continue }
            $ipInt = [uint32](([byte[]]($hostIp.Split('.') | ForEach-Object { [byte]$_ }))[0] -shl 24 `
                            -bor ([byte[]]($hostIp.Split('.') | ForEach-Object { [byte]$_ }))[1] -shl 16 `
                            -bor ([byte[]]($hostIp.Split('.') | ForEach-Object { [byte]$_ }))[2] -shl 8 `
                            -bor ([byte[]]($hostIp.Split('.') | ForEach-Object { [byte]$_ }))[3])
            $netInt = [uint32](([byte[]]($n.Network.Split('.') | ForEach-Object { [byte]$_ }))[0] -shl 24 `
                             -bor ([byte[]]($n.Network.Split('.') | ForEach-Object { [byte]$_ }))[1] -shl 16 `
                             -bor ([byte[]]($n.Network.Split('.') | ForEach-Object { [byte]$_ }))[2] -shl 8 `
                             -bor ([byte[]]($n.Network.Split('.') | ForEach-Object { [byte]$_ }))[3])
            $maskInt = [uint32](([byte[]]($n.Mask.Split('.') | ForEach-Object { [byte]$_ }))[0] -shl 24 `
                              -bor ([byte[]]($n.Mask.Split('.') | ForEach-Object { [byte]$_ }))[1] -shl 16 `
                              -bor ([byte[]]($n.Mask.Split('.') | ForEach-Object { [byte]$_ }))[2] -shl 8 `
                              -bor ([byte[]]($n.Mask.Split('.') | ForEach-Object { [byte]$_ }))[3])
            if (($ipInt -band $maskInt) -eq $netInt) { $inNet = $true; break }
        }
        if (-not $inNet) { continue }

        $found += [pscustomobject]@{
            Ip     = $row.Ip
            Mac    = $row.Mac
            Source = 'L1 arp+oui'
            Note   = "mac=$($row.Mac) type=$($row.Type)"
        }
    }
    return $found
}

# ======================================================================
# L2：mDNS
# ======================================================================
function Get-MdnsCandidate {
    <# mDNS 在 Windows 上不稳定（实测成功率约 62%），因此只作辅路径，重试 3 次。 #>
    if (-not (Test-WindowsBinary 'Resolve-DnsName')) { return @() }
    for ($attempt = 1; $attempt -le 3; $attempt++) {
        try {
            $records = Resolve-DnsName -Name $script:MdnsHostName -Type A -ErrorAction Stop -QuickTimeout
            $ips = @($records | Where-Object {
                $_.PSObject.Properties['Type'] -and $_.Type -eq 'A' -and
                $_.PSObject.Properties['IPAddress'] -and $_.IPAddress
            } | ForEach-Object { $_.IPAddress })
            $ips = @($ips | Where-Object { Test-IPv4Literal $_ } | Select-Object -Unique)
            if ($ips.Count -gt 0) {
                return @($ips | ForEach-Object {
                    [pscustomobject]@{ Ip = $_; Mac = ''; Source = 'L2 mdns'; Note = "attempts=$attempt" }
                })
            }
        } catch { }
        if ($attempt -lt 3) { Start-Sleep -Milliseconds 400 }
    }
    return @()
}

# ======================================================================
# L3：端口扫描
# ======================================================================
function Get-Intranet24Host {
    <# 生成网段内主机地址，排除网络地址、广播地址与本机地址。 #>
    param([Parameter(Mandatory)]$Network)
    $netParts = $Network.Network.Split('.') | ForEach-Object { [int]$_ }
    $bcastParts = $Network.Broadcast.Split('.') | ForEach-Object { [int]$_ }
    $first = ([int64]$netParts[0] -shl 24) + ([int64]$netParts[1] -shl 16) + ([int64]$netParts[2] -shl 8) + $netParts[3] + 1
    $last = ([int64]$bcastParts[0] -shl 24) + ([int64]$bcastParts[1] -shl 16) + ([int64]$bcastParts[2] -shl 8) + $bcastParts[3] - 1
    for ($i = $first; $i -le $last; $i++) {
        $ip = '{0}.{1}.{2}.{3}' -f (($i -shr 24) -band 255), (($i -shr 16) -band 255), (($i -shr 8) -band 255), ($i -band 255)
        if ($ip -ne $Network.LocalIp) { $ip }
    }
}

function Test-Intranet24Port {
    <#
      L3：对每个直连网段**并发**探测 TCP:22。
      并发度由 -Parallel 控制；单点超时 -TimeoutMs（默认 1.5s）。

      实现约束（实测踩坑，勿改）：并发必须靠 TcpClient.BeginConnect 的异步句柄 +
      主线程 WaitAny 轮询实现，**不得**用 [Task]::Run / Start-ThreadJob / ForEach-Object -Parallel
      去跑 PowerShell 脚本块 —— 线程池线程上没有 Runspace，脚本块会抛
      PSInvalidOperationException「此线程中没有可用于运行脚本的运行空间」，
      被 catch 吞掉后表现为「整个网段一个都扫不到」（本文件早期版本的实测故障）。
    #>
    param(
        [Parameter(Mandatory)]$Network,
        [int]$Port = 22,
        [int]$TimeoutMs = 1500,
        [int]$Parallel = 48
    )

    if ($Network.HostCount -gt 4094) {
        Write-CarWarn "网段 $($Network.Network)/$($Network.PrefixLen) 主机数 $($Network.HostCount) 过大，跳过 L3 扫描（改用 L1/L2 或 -CarIp）"
        return @()
    }

    $hosts = @(Get-Intranet24Host -Network $Network)
    $found = @()
    # 用普通数组而非 List[object]：PowerShell 7.6 下 @($someList) 会抛
    # 「Argument types do not match」（实测：@(List[object]) 失败、List.ToArray() 正常）。
    $pending = @()
    $deadline = [DateTime]::UtcNow.AddMilliseconds($TimeoutMs)

    $index = 0
    while ($index -lt $hosts.Count -or $pending.Count -gt 0) {
        while ($index -lt $hosts.Count -and $pending.Count -lt $Parallel) {
            $client = New-Object System.Net.Sockets.TcpClient
            $client.LingerState = New-Object System.Net.Sockets.LingerOption($true, 0)
            try {
                $handle = $client.BeginConnect($hosts[$index], $Port, $null, $null)
                $pending += [pscustomobject]@{ Ip = $hosts[$index]; Client = $client; Handle = $handle; Done = $false }
            } catch {
                try { $client.Close() } catch { }
            }
            $index++
        }
        if ($pending.Count -eq 0) { continue }

        # 只在「还有未完成句柄」上等待，避免 WaitAny 对已完成句柄立即返回导致忙等。
        # 显式转成 WaitHandle[]：泛型 Object[] 在部分 .NET 上会让 WaitAny 报类型不匹配。
        $live = @($pending | Where-Object { -not $_.Done } | ForEach-Object { $_.Handle.AsyncWaitHandle })
        if ($live.Count -gt 0) {
            [void][System.Threading.WaitHandle]::WaitAny([System.Threading.WaitHandle[]]$live, 25)
        }

        # 收口：完成的、或已超过单点超时的（视为不可达）都出列
        foreach ($entry in $pending) {
            if ($entry.Done) { continue }
            if (-not $entry.Handle.IsCompleted -and [DateTime]::UtcNow -lt $deadline) { continue }
            $entry.Done = $true
            if ($entry.Handle.IsCompleted) {
                try {
                    $entry.Client.EndConnect($entry.Handle)
                    $found += [pscustomobject]@{ Ip = $entry.Ip; Mac = ''; Source = 'L3 scan22'; Note = "net=$($Network.Network)/$($Network.PrefixLen)" }
                } catch { }
            }
            try { $entry.Client.Close() } catch { }
        }
        $pending = @($pending | Where-Object { -not $_.Done })

        # 仍有新主机待发起时，为下一轮连接重置超时基准
        if ($index -lt $hosts.Count -and [DateTime]::UtcNow -ge $deadline) {
            $deadline = [DateTime]::UtcNow.AddMilliseconds($TimeoutMs)
        }
    }

    return $found
}

function Get-ScanCandidate {
    <# L3 入口：对每个直连网段依次并发扫描 TCP:22。 #>
    $found = @()
    foreach ($n in @(Get-DirectNetwork)) {
        $found += Test-Intranet24Port -Network $n -Port 22 -TimeoutMs $ScanTimeoutMs
    }
    return $found
}

# ======================================================================
# 无线链路预热与作用域内保活（防 Realtek 8852BE STA 休眠丢包）
# ======================================================================
function Send-CarIcmpWarmup {
    <#
      建连前发送 2 次轻量 ICMP 预热包，唤醒无线链路省电状态。
      非致命：超时或异常一律吞掉，不阻断主流程。
    #>
    param(
        [Parameter(Mandatory)][AllowEmptyString()][string]$Target,
        [int]$Count = 2,
        [int]$TimeoutMs = 800,
        [int]$DelayMs = 50
    )
    if ([string]::IsNullOrWhiteSpace($Target) -or -not (Test-IPv4Literal $Target)) { return }
    $ping = $null
    try {
        $ping = New-Object System.Net.NetworkInformation.Ping
        for ($i = 0; $i -lt $Count; $i++) {
            try {
                [void]$ping.Send($Target, $TimeoutMs)
            } catch { }
            if (($i + 1) -lt $Count -and $DelayMs -gt 0) {
                Start-Sleep -Milliseconds $DelayMs
            }
        }
    } catch { }
    finally {
        if ($ping) { try { $ping.Dispose() } catch { } }
    }
}

function Start-CarScopedKeepalive {
    <#
      启动隐藏的 `ping.exe -t -w 1000 <ip>` 子进程，仅在调用方 try/finally 作用域内保活。
      必须与 Stop-CarScopedKeepalive 成对使用；启动失败时返回 $null（非致命）。
    #>
    param(
        [Parameter(Mandatory)][AllowEmptyString()][string]$Target
    )
    if ([string]::IsNullOrWhiteSpace($Target) -or -not (Test-IPv4Literal $Target)) { return $null }
    $pingExe = Get-CommandPath 'ping.exe'
    if (-not $pingExe) { $pingExe = 'ping.exe' }
    $proc = $null
    try {
        $psi = New-Object System.Diagnostics.ProcessStartInfo
        $psi.FileName = $pingExe
        Set-ProcessStartInfoArguments -StartInfo $psi -ArgumentList @('-t', '-w', '1000', $Target)
        $psi.UseShellExecute = $false
        $psi.CreateNoWindow = $true
        $psi.RedirectStandardInput = $true
        $psi.RedirectStandardOutput = $true
        $psi.RedirectStandardError = $true

        $proc = New-Object System.Diagnostics.Process
        $proc.StartInfo = $psi
        if (-not $proc.Start()) {
            $proc.Dispose()
            return $null
        }
        try { $proc.StandardInput.Close() } catch { }
        try { $proc.BeginOutputReadLine() } catch { }
        try { $proc.BeginErrorReadLine() } catch { }
        return $proc
    } catch {
        if ($proc) { try { $proc.Dispose() } catch { } }
        return $null
    }
}

function Stop-CarScopedKeepalive {
    <# 结束 Start-CarScopedKeepalive 启动的 ping.exe 子进程并释放句柄（幂等）。 #>
    param(
        [Parameter(Position = 0)][AllowNull()]$Process = $null
    )
    if ($null -eq $Process) { return }
    try {
        if (-not $Process.HasExited) {
            $Process.Kill()
            [void]$Process.WaitForExit(2000)
        }
    } catch { }
    finally {
        try { $Process.CancelOutputRead() } catch { }
        try { $Process.CancelErrorRead() } catch { }
        try { $Process.Dispose() } catch { }
    }
}

# ======================================================================
# 统一校验：TCP:22 + SSH banner
# ======================================================================
function Test-CarSshBanner {
    <#
      连接到候选并读取 SSH banner 首行；匹配 $script:SshBannerPattern 才判定为车端。
      返回 PSCustomObject：Ok / Banner / Reason
    #>
    param(
        [Parameter(Mandatory)][string]$Target,
        [int]$Port = 22,
        [int]$TimeoutMs = 2500
    )
    Send-CarIcmpWarmup -Target $Target
    $client = $null
    $reader = $null
    try {
        $client = New-Object System.Net.Sockets.TcpClient
        $connect = $client.BeginConnect($Target, $Port, $null, $null)
        if (-not $connect.AsyncWaitHandle.WaitOne($TimeoutMs, $false)) {
            return [pscustomobject]@{ Ok = $false; Banner = ''; Reason = "TCP:$Port 连接超时（${TimeoutMs}ms）" }
        }
        $client.EndConnect($connect)
        $client.ReceiveTimeout = $TimeoutMs
        $stream = $client.GetStream()
        $stream.ReadTimeout = $TimeoutMs
        $reader = New-Object System.IO.StreamReader($stream, [System.Text.Encoding]::ASCII)
        $readTask = $reader.ReadLineAsync()
        if (-not $readTask.Wait($TimeoutMs)) {
            return [pscustomobject]@{ Ok = $false; Banner = ''; Reason = '已连上但未在超时内收到 SSH banner' }
        }
        $banner = [string]$readTask.Result
        if ([string]::IsNullOrWhiteSpace($banner)) {
            return [pscustomobject]@{ Ok = $false; Banner = ''; Reason = 'SSH banner 为空' }
        }
        if ($banner -match $script:SshBannerPattern) {
            return [pscustomobject]@{ Ok = $true; Banner = $banner.Trim(); Reason = '' }
        }
        return [pscustomobject]@{ Ok = $false; Banner = $banner.Trim(); Reason = 'banner 不匹配 Debian OpenSSH（非车端主机）' }
    } catch {
        return [pscustomobject]@{ Ok = $false; Banner = ''; Reason = $_.Exception.Message }
    } finally {
        if ($reader) { try { $reader.Dispose() } catch { } }
        if ($client) { try { $client.Close() } catch { } }
    }
}

# ======================================================================
# 发现主流程
# ======================================================================
function Get-CarIpCandidate {
    <#
      三级发现（可用 -Sources 位掩码裁剪，便于分别验证各路径的独立性）。
      源位：1 = L1 arp+oui，2 = L2 mdns，4 = L3 scan22
    #>
    param([int]$Sources = 7)

    $found = @()
    if ($Sources -band 1) {
        Invoke-ArpPrime
        $found += Get-ArpCandidate
    }
    if ($Sources -band 2) { $found += Get-MdnsCandidate }
    if ($Sources -band 4) { $found += Get-ScanCandidate }
    return $found
}

function Resolve-CarIp {
    <#
      三级发现 + 统一校验；返回唯一 IPv4 字符串，失败时打印可操作提示并以非 0 退出。
      当显式传入 -CarIp 且设置了 -SkipExplicitBannerProbe 时，仅验证 IPv4 格式后直接返回，
      避免在操作类命令（run/script/put/get/shell/ssh）启动 ssh/scp 前重复开关 TCP:22。
    #>
    param([switch]$SkipExplicitBannerProbe)

    if ($CarIp) {
        if (-not (Test-IPv4Literal $CarIp)) {
            Write-CarError "-CarIp 不是合法 IPv4 字面量：'$CarIp'"
            exit $script:ExitUsage
        }
        if ($SkipExplicitBannerProbe) {
            Write-CarInfo "[直连] 使用显式 -CarIp：$CarIp（跳过额外 banner 预探测）"
            return $CarIp
        }
        $probe = Test-CarSshBanner -Target $CarIp -TimeoutMs $BannerTimeoutMs
        if (-not $probe.Ok) {
            Write-CarError "显式指定的 -CarIp 未通过校验：$($probe.Reason)"
            Write-CarInfo  '        请确认车已上电、与本机在同一网段、sshd 已启动。'
            exit $script:ExitUnreachable
        }
        Write-CarInfo "[发现] 使用显式 -CarIp；banner=$($probe.Banner)"
        return $CarIp
    }

    $candidates = @(Get-CarIpCandidate -Sources $Sources)

    # 去重（按 IP 保留首个来源）
    $seen = @{}
    $unique = @()
    foreach ($c in $candidates) {
        if ([string]::IsNullOrWhiteSpace($c.Ip)) { continue }
        if ($seen.ContainsKey($c.Ip)) { continue }
        $seen[$c.Ip] = $true
        $unique += $c
    }

    if ($unique.Count -eq 0) {
        Write-CarError '未发现任何候选车端（L1 arp+OUI / L2 mDNS / L3 TCP:22 扫描均无结果）。'
        Write-CarInfo  '        排查建议：① 车是否已上电并连上本机热点；② 本机热点是否处于开启状态；'
        Write-CarInfo  '                  ③ 用 `arp -a` 看热点网段内是否有树莓派 OUI 条目；'
        Write-CarInfo  '                  ④ 已知地址时用 -CarIp 显式指定。'
        exit $script:ExitNotFound
    }

    $valid = @()
    foreach ($c in $unique) {
        $probe = Test-CarSshBanner -Target $c.Ip -TimeoutMs $BannerTimeoutMs
        if ($probe.Ok) {
            $valid += [pscustomobject]@{ Ip = $c.Ip; Mac = $c.Mac; Source = $c.Source; Note = $c.Note; Banner = $probe.Banner }
        }
    }

    if ($valid.Count -eq 0) {
        Write-CarError "发现 $($unique.Count) 个候选，但全部未通过 SSH banner 校验（要求匹配 Debian OpenSSH）："
        foreach ($c in $unique) { Write-CarInfo ("        - {0}  来源={1} {2}" -f $c.Ip, $c.Source, $c.Note) }
        exit $script:ExitUnreachable
    }

    if ($valid.Count -gt 1) {
        Write-CarError "发现 $($valid.Count) 个候选均通过校验，无法唯一确定车端 —— 本脚本不做猜测。"
        Write-CarInfo  '        请用 -CarIp <ip> 显式指定：'
        foreach ($c in $valid) { Write-CarInfo ("        - {0}  来源={1} {2}  banner={3}" -f $c.Ip, $c.Source, $c.Note, $c.Banner) }
        exit $script:ExitAmbiguous
    }

    $hit = $valid[0]
    Write-CarInfo "[发现] 车端 = $($hit.Ip)  （来源=$($hit.Source) $($hit.Note)；banner=$($hit.Banner)）"
    return $hit.Ip
}

# ======================================================================
# SSH / SCP 调用封装
# ======================================================================
function Get-CarSshOptions {
    <# 组装 ssh 与 scp 共享的连接与保活参数（避免高负载/AP 场景下 QoS 或超时断连）。 #>
    param(
        [Parameter(Mandatory)][string]$KnownHosts,
        [string]$KeyPath
    )
    $opts = @(
        '-o', 'BatchMode=yes',
        '-o', 'ConnectTimeout=20',
        '-o', 'IPQoS=none',
        '-o', 'ServerAliveInterval=5',
        '-o', 'ServerAliveCountMax=3',
        '-o', 'StrictHostKeyChecking=accept-new',
        '-o', "UserKnownHostsFile=$KnownHosts",
        '-o', 'LogLevel=ERROR'
    )
    if ($KeyPath) {
        $opts += @('-i', $KeyPath, '-o', 'IdentitiesOnly=yes')
    }
    return $opts
}

function Get-SshSession {
    <# 组装 SSH/SCP 公共参数，决定认证方式。返回对象，绝不包含打印口令的路径。 #>
    param([Parameter(Mandatory)]$Env)

    $knownHostsDir = Join-Path $env:TEMP '5g-car'
    if (-not (Test-Path -LiteralPath $knownHostsDir)) {
        New-Item -ItemType Directory -Path $knownHostsDir -Force | Out-Null
    }
    $knownHosts = Join-Path $knownHostsDir 'known_hosts'

    $keyPath = $null
    $keyOrigin = ''
    if ($IdentityFile) {
        if (-not (Test-Path -LiteralPath $IdentityFile -PathType Leaf)) {
            Write-CarError "-IdentityFile 指定的私钥不存在：$IdentityFile"
            exit $script:ExitUsage
        }
        $keyPath = $IdentityFile
        $keyOrigin = '-IdentityFile 显式指定'
    } else {
        $defaultKey = Join-Path (Join-Path $env:USERPROFILE '.ssh') 'id_ed25519_car'
        if (Test-Path -LiteralPath $defaultKey -PathType Leaf) {
            $keyPath = $defaultKey
            $keyOrigin = '默认密钥路径探测'
        }
    }
    $script:ResolvedKeyPath = $keyPath

    $sshpassPath = $null
    $authMode = ''
    if ($keyPath) {
        $authMode = 'key'
    } elseif ($Env.HasPassword -and (Test-WindowsBinary 'sshpass')) {
        $sshpassPath = Get-CommandPath 'sshpass'
        $authMode = 'sshpass'
    } elseif ($Env.HasPassword) {
        $authMode = 'interactive'
        Write-CarWarn '未探测到 SSH 密钥，且 PATH 中无 sshpass；将退回交互式口令输入。'
    } else {
        $authMode = 'interactive'
        Write-CarWarn '凭据文件中没有可用口令，且未探测到 SSH 密钥；将退回交互式口令输入。'
    }

    $sshArgs = @(Get-CarSshOptions -KnownHosts $knownHosts -KeyPath $keyPath)

    return [pscustomobject]@{
        SshPath     = (Get-CommandPath 'ssh')
        ScpPath     = (Get-CommandPath 'scp')
        CmdPath     = (Get-CommandPath 'cmd')
        SshpassPath = $sshpassPath
        AuthMode    = $authMode
        KeyPath     = $keyPath
        KeyOrigin   = $keyOrigin
        SshArgs     = $sshArgs
        KnownHosts  = $knownHosts
    }
}

function Invoke-NativeCommand {
    <#
      运行外部命令并返回退出码，且**不污染 PowerShell 输出流**。
      动机：PowerShell 会把原生命令的 stdout 并入函数输出流，用 `& $exe` 会让返回值变成
      「远端输出 + 返回对象」的数组，调用方随后读不到 .ExitCode（本文件早期版本的实测故障）。
      这里用 ProcessStartInfo 让子进程直接继承控制台：输出实时可见，函数只返回 Int32。

      -RawCommandLine 走 Arguments（不转义、整串交给目标程序），仅供 cmd.exe /c 这类
      需要自己解释重定向与引号的目标使用。
    #>
    param(
        [Parameter(Mandatory)][string]$FilePath,
        [string[]]$ArgumentList,
        [string]$RawCommandLine,
        [string]$PasswordEnvValue
    )

    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = $FilePath
    if ($PSBoundParameters.ContainsKey('RawCommandLine')) {
        $psi.Arguments = $RawCommandLine
    } else {
        Set-ProcessStartInfoArguments -StartInfo $psi -ArgumentList $ArgumentList
    }
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $false
    $psi.RedirectStandardError = $false
    if ($PSBoundParameters.ContainsKey('PasswordEnvValue')) {
        $psi.EnvironmentVariables['SSHPASS'] = $PasswordEnvValue
    }

    $proc = New-Object System.Diagnostics.Process
    $proc.StartInfo = $psi
    [void]$proc.Start()
    $proc.WaitForExit()
    return $proc.ExitCode
}

function Invoke-CarSsh {
    <# 非交互执行：ssh [opts] user@ip <remoteCommandArgs...>；返回 PSCustomObject（ExitCode）。 #>
    param(
        [Parameter(Mandatory)]$Session,
        [Parameter(Mandatory)]$Env,
        [Parameter(Mandatory)][string]$Target,
        [Parameter(Mandatory)][string[]]$RemoteArgs,
        [switch]$AllowNonZero
    )

    $destination = "$($Env.User)@$Target"
    $exe = $Session.SshPath
    $rest = @()
    $useSshpass = ($Session.AuthMode -eq 'sshpass')
    if ($useSshpass) {
        $exe = $Session.SshpassPath
        $rest += @('-e', $Session.SshPath)
    }
    $rest += $Session.SshArgs
    $rest += @($destination)
    $rest += $RemoteArgs

    Send-CarIcmpWarmup -Target $Target
    $keepalive = Start-CarScopedKeepalive -Target $Target
    try {
        if ($useSshpass) {
            $code = Invoke-NativeCommand -FilePath $exe -ArgumentList $rest -PasswordEnvValue $Env.Password
        } else {
            $code = Invoke-NativeCommand -FilePath $exe -ArgumentList $rest
        }
    } finally {
        Stop-CarScopedKeepalive -Process $keepalive
    }

    if ($code -ne 0 -and -not $AllowNonZero) {
        Write-CarError "远端命令执行失败（ssh 退出码 $code）。"
        Write-CarInfo  '        提示：255 = SSH 连接/认证失败；其余为远端命令自身退出码。'
    }
    return [pscustomobject]@{ ExitCode = $code }
}

function Invoke-CarScp {
    <# scp [opts] src dst；参数顺序由调用方给出。 #>
    param(
        [Parameter(Mandatory)]$Session,
        [Parameter(Mandatory)]$Env,
        [Parameter(Mandatory)][string[]]$ScpArgs,
        [string]$Target = ''
    )
    if (-not $Session.ScpPath) {
        Write-CarError '未在本机 PATH 中找到 scp（OpenSSH 客户端）。'
        exit $script:ExitDependency
    }

    $keepaliveTarget = $Target
    if ([string]::IsNullOrWhiteSpace($keepaliveTarget)) {
        foreach ($a in $ScpArgs) {
            if ($a -match '@(\d{1,3}(?:\.\d{1,3}){3}):') {
                $keepaliveTarget = $Matches[1]
                break
            }
        }
    }

    $scpOpts = @(Get-CarSshOptions -KnownHosts $Session.KnownHosts -KeyPath $Session.KeyPath)

    $exe = $Session.ScpPath
    $rest = @()
    $useSshpass = ($Session.AuthMode -eq 'sshpass')
    if ($useSshpass) {
        $exe = $Session.SshpassPath
        $rest += @('-e', $Session.ScpPath)
    }
    $rest += $scpOpts
    $rest += $ScpArgs

    $keepalive = $null
    if (-not [string]::IsNullOrWhiteSpace($keepaliveTarget) -and (Test-IPv4Literal $keepaliveTarget)) {
        Send-CarIcmpWarmup -Target $keepaliveTarget
        $keepalive = Start-CarScopedKeepalive -Target $keepaliveTarget
    }
    try {
        if ($useSshpass) {
            $code = Invoke-NativeCommand -FilePath $exe -ArgumentList $rest -PasswordEnvValue $Env.Password
        } else {
            $code = Invoke-NativeCommand -FilePath $exe -ArgumentList $rest
        }
    } finally {
        Stop-CarScopedKeepalive -Process $keepalive
    }
    if ($code -ne 0) {
        Write-CarError "scp 失败（退出码 $code）。"
        Write-CarInfo  '        提示：确认远端目录存在且当前用户可写；本机无 rsync，传输一律走 scp。'
    }
    return $code
}

function Resolve-RemotePath {
    <# 远端相对路径挂到 CAR_WORKDIR 下；绝对路径与 ~ 原样返回。 #>
    param([Parameter(Mandatory)][string]$Path, [string]$WorkDir)
    if ($Path.StartsWith('/') -or $Path.StartsWith('~')) { return $Path }
    if ([string]::IsNullOrWhiteSpace($WorkDir)) { return $Path }
    return ($WorkDir.TrimEnd('/') + '/' + $Path)
}

# ======================================================================
# 子命令实现
# ======================================================================
function Invoke-CarScriptUpload {
    <#
      上传本地 .sh 并在车端执行。
      必须走「LF 换行的 .sh 文件 + cmd /c 重定向 bash -s」通路：
      PowerShell 字符串管道喂远端会双重损坏（CRLF 残留 → `$'sort\r'` 报错；引号被吞 → syntax error）。
    #>
    param(
        [Parameter(Mandatory)]$Session,
        [Parameter(Mandatory)]$Env,
        [Parameter(Mandatory)][string]$Target,
        [Parameter(Mandatory)][string]$LocalPath
    )

    if (-not (Test-Path -LiteralPath $LocalPath -PathType Leaf)) {
        Write-CarError "本地脚本不存在：$LocalPath"
        exit $script:ExitUsage
    }

    $tmpRoot = Join-Path $env:TEMP '5g-car'
    if (-not (Test-Path -LiteralPath $tmpRoot)) { New-Item -ItemType Directory -Path $tmpRoot -Force | Out-Null }
    $tmpScript = Join-Path $tmpRoot 'remote_script.sh'

    # 统一转成 LF 并去 BOM —— 这是规避「\r: command not found」的关键
    $content = Get-Content -LiteralPath $LocalPath -Raw -Encoding UTF8
    if ($null -eq $content) { $content = '' }
    $content = $content -replace "`r`n", "`n" -replace "`r", "`n"
    if ($content.StartsWith([char]0xFEFF)) { $content = $content.Substring(1) }
    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText($tmpScript, $content, $utf8NoBom)

    $lfCount = ([regex]::Matches($content, "`n")).Count
    $crCount = ([regex]::Matches($content, "`r")).Count
    Write-CarInfo "[script] 本地 $LocalPath → LF 归一化（LF=$lfCount CR=$crCount）→ $([System.IO.Path]::GetFileName($tmpScript))"

    $destination = "$($Env.User)@$Target"

    Send-CarIcmpWarmup -Target $Target
    $keepalive = Start-CarScopedKeepalive -Target $Target
    try {
        # 通路 A 要求所有路径无空格且无 cmd 元字符（cmd /c 命中 `<` 时会吞掉首尾引号）。
        # 含空格时先试 8.3 短名；仍含空格则退回通路 B。
        $shortScript = Get-ShortPath $tmpScript
        $shortSsh = Get-ShortPath $Session.SshPath
        $shortKnownHosts = Get-ShortPath $Session.KnownHosts
        $shortKey = if ($Session.KeyPath) { Get-ShortPath $Session.KeyPath } else { '' }
        $shortSshpass = if ($Session.SshpassPath) { Get-ShortPath $Session.SshpassPath } else { '' }

        $pathAOk = (Test-CmdSafePath $shortScript) -and
                   (Test-CmdSafePath $shortSsh) -and
                   (Test-CmdSafePath $shortKnownHosts) -and
                   ((-not $shortKey) -or (Test-CmdSafePath $shortKey)) -and
                   ((-not $shortSshpass) -or (Test-CmdSafePath $shortSshpass))

        if ($pathAOk) {
            # 通路 A（首选）：cmd /c 重定向，< 由 cmd 解释，脚本内容不经过 PowerShell 字符串管道。
            $sshArgParts = @()
            for ($i = 0; $i -lt $Session.SshArgs.Count; $i++) {
                $a = $Session.SshArgs[$i]
                if ($a -eq $Session.KnownHosts -and $shortKnownHosts) { $a = $shortKnownHosts }
                if ($Session.KeyPath -and $a -eq $Session.KeyPath -and $shortKey) { $a = $shortKey }
                $sshArgParts += (ConvertTo-CmdArg $a)
            }
            $sshArgParts += (ConvertTo-CmdArg $destination)
            $sshArgParts += @('bash', '-s')

            if ($Session.AuthMode -eq 'sshpass') {
                $inner = ('{0} -e {1} {2} < {3}' -f $shortSshpass, $shortSsh, ($sshArgParts -join ' '), $shortScript)
            } else {
                $inner = ('{0} {1} < {2}' -f $shortSsh, ($sshArgParts -join ' '), $shortScript)
            }
            Write-CarInfo '[script] 通路 A：cmd /c 重定向 bash -s'
            $rawCmd = '/c ' + $inner
            if ($Session.AuthMode -eq 'sshpass') {
                $code = Invoke-NativeCommand -FilePath $Session.CmdPath -RawCommandLine $rawCmd -PasswordEnvValue $Env.Password
            } else {
                $code = Invoke-NativeCommand -FilePath $Session.CmdPath -RawCommandLine $rawCmd
            }
        } else {
            # 通路 B（回退）：路径含空格且取不到短名时，改用 stdin 重定向
            Write-CarWarn '路径含空格且无可用 8.3 短名，回退到 stdin 重定向通路。'
            $exe = $Session.SshPath
            $argList = $Session.SshArgs + @($destination, 'bash', '-s')
            $psi = New-Object System.Diagnostics.ProcessStartInfo
            if ($Session.AuthMode -eq 'sshpass') {
                $exe = $Session.SshpassPath
                $argList = @('-e') + @($Session.SshPath) + $argList
                $psi.EnvironmentVariables['SSHPASS'] = $Env.Password
            }
            $psi.FileName = $exe
            Set-ProcessStartInfoArguments -StartInfo $psi -ArgumentList $argList
            $psi.UseShellExecute = $false
            $psi.RedirectStandardInput = $true
            Write-CarInfo '[script] 通路 B：stdin 重定向'
            $proc = New-Object System.Diagnostics.Process
            $proc.StartInfo = $psi
            [void]$proc.Start()
            $proc.StandardInput.Write($content)
            $proc.StandardInput.Close()
            $proc.WaitForExit()
            $code = $proc.ExitCode
        }
    } finally {
        Stop-CarScopedKeepalive -Process $keepalive
        Remove-Item -LiteralPath $tmpScript -Force -ErrorAction SilentlyContinue
    }

    if ($code -ne 0) {
        Write-CarError "远端脚本执行失败（退出码 $code）。"
        Write-CarInfo  '        提示：若看到 `\r: command not found` 或 syntax error，说明脚本没走 LF 归一化通路。'
    }
    return $code
}

function Show-CarUsage {
    Write-CarInfo @'
用法：
  pwsh -File .\scripts\car\car.ps1 <子命令> [参数] [-CarIp <ip>] [-IdentityFile <path>]

子命令：
  ip                     仅发现并打印车端 IPv4（机器可读，只输出一行 IP）
  check                  连通性 + 身份自检（hostname / IP / OS / kernel / 当前用户）
  run <command>          在车端执行一条命令并回显输出与退出码
  script <local.sh>      上传本地 .sh 并在车端执行
  put <local> <remote>   scp 上传（远端相对路径挂到 CAR_WORKDIR 下）
  get <remote> <local>   scp 下载
  shell                  交互式 SSH
  ssh [args...]          其余参数原样透传给 ssh

选项：
  -CarIp <ip>            显式指定车端 IPv4，跳过自动发现（操作命令直连，ip/check 仍校验 banner）
  -IdentityFile <path>   显式指定 SSH 私钥
  -ScanTimeoutMs <ms>    L3 端口扫描单点超时（默认 1500）
  -BannerTimeoutMs <ms>  SSH banner 校验超时（默认 2500）
  -Sources <1-7>         调试用：裁剪发现来源 1=L1 arp+oui 2=L2 mdns 4=L3 scan22（默认 7 全开）
  -Help                  显示本帮助信息并退出

凭据：从本地未入库文件 .env.car 读取（查找顺序：① 当前仓库根 ② 主仓库根(worktree回退) ③ 用户主目录），绝不打印、绝不落盘。
'@
}

# ======================================================================
# 主流程
# ======================================================================
function Invoke-Main {
    if ($Help) {
        Show-CarUsage
        exit $script:ExitOk
    }

    if ([string]::IsNullOrWhiteSpace($Command)) {
        Show-CarUsage
        exit $script:ExitUsage
    }

    $sub = $Command.ToLowerInvariant()
    if ($sub -in @('help', '-h', '--help')) {
        Show-CarUsage
        exit $script:ExitOk
    }

    # 不需要车端地址的子命令优先处理
    if ($sub -notin @('ip', 'check', 'run', 'script', 'put', 'get', 'shell', 'ssh')) {
        Write-CarError "未知子命令：$Command"
        Show-CarUsage
        exit $script:ExitUsage
    }

    if ($CarIp -and -not (Test-IPv4Literal $CarIp)) {
        Write-CarError "-CarIp 不是合法 IPv4 字面量：'$CarIp'"
        exit $script:ExitUsage
    }

    if ($sub -eq 'ip') {
        # 机器可读契约：stdout 只有 IP 一行；发现过程说明走 stderr，不污染管道消费方
        $script:InfoToStderr = $true
        $resolved = Resolve-CarIp
        Write-Output $resolved
        exit $script:ExitOk
    }

    if (-not (Test-WindowsBinary 'ssh')) {
        Write-CarError '未在本机 PATH 中找到 ssh（OpenSSH 客户端）。'
        exit $script:ExitDependency
    }

    $env = Get-CarEnv
    $target = Resolve-CarIp -SkipExplicitBannerProbe:($sub -ne 'check')
    $session = Get-SshSession -Env $env
    $argCount = if ($null -eq $Arguments) { 0 } else { @($Arguments).Count }

    switch ($sub) {
        'check' {
            $envOrigin = switch ($env.EnvSource) {
                'worktree'    { '当前仓库根' }
                'common_root' { '主仓库根(worktree回退)' }
                default       { '用户主目录' }
            }
            Write-CarInfo "[自检] 车端 $target ；凭据来源=$envOrigin ；认证方式=$($session.AuthMode)$(if ($session.KeyPath) { "（$($session.KeyOrigin)）" } else { '' })"
            $remote = 'echo "hostname=$(hostname)"; echo "ipv4=$(hostname -I | awk ''{print $1}'')"; echo "os=$(. /etc/os-release; echo $PRETTY_NAME)"; echo "kernel=$(uname -sr)"; echo "user=$(whoami)"; echo "arch=$(uname -m)"'
            $r = Invoke-CarSsh -Session $session -Env $env -Target $target -RemoteArgs @($remote)
            if ($r.ExitCode -ne 0) { exit $r.ExitCode }
            exit $script:ExitOk
        }

        'run' {
            if ($argCount -lt 1) {
                Write-CarError 'run 需要一条远端命令，例如：run ''hostname -I'''
                exit $script:ExitUsage
            }
            $remote = ($Arguments -join ' ')
            $r = Invoke-CarSsh -Session $session -Env $env -Target $target -RemoteArgs @($remote) -AllowNonZero
            Write-CarInfo "[退出码] $($r.ExitCode)"
            exit $r.ExitCode
        }

        'script' {
            if ($argCount -lt 1) {
                Write-CarError 'script 需要一个本地 .sh 路径，例如：script .\scripts\car\tests\smoke.sh'
                exit $script:ExitUsage
            }
            $code = Invoke-CarScriptUpload -Session $session -Env $env -Target $target -LocalPath $Arguments[0]
            Write-CarInfo "[退出码] $code"
            exit $code
        }

        'put' {
            if ($argCount -lt 2) {
                Write-CarError 'put 需要 <local> <remote>'
                exit $script:ExitUsage
            }
            $local = $Arguments[0]
            if (-not (Test-Path -LiteralPath $local)) {
                Write-CarError "本地路径不存在：$local"
                exit $script:ExitUsage
            }
            $remote = Resolve-RemotePath -Path $Arguments[1] -WorkDir $env.WorkDir
            $dest = "$($env.User)@${target}:$remote"
            Write-CarInfo "[put] $local → $remote （无 rsync，走 scp）"
            $code = Invoke-CarScp -Session $session -Env $env -ScpArgs @($local, $dest) -Target $target
            exit $code
        }

        'get' {
            if ($argCount -lt 2) {
                Write-CarError 'get 需要 <remote> <local>'
                exit $script:ExitUsage
            }
            $remote = Resolve-RemotePath -Path $Arguments[0] -WorkDir $env.WorkDir
            $local = $Arguments[1]
            $localDir = Split-Path -Path $local -Parent
            if ($localDir -and -not (Test-Path -LiteralPath $localDir)) {
                New-Item -ItemType Directory -Path $localDir -Force | Out-Null
            }
            $src = "$($env.User)@${target}:$remote"
            Write-CarInfo "[get] $remote → $local （无 rsync，走 scp）"
            $code = Invoke-CarScp -Session $session -Env $env -ScpArgs @($src, $local) -Target $target
            exit $code
        }

        'shell' {
            $sshArgs = $session.SshArgs + @("$($env.User)@$target")
            Send-CarIcmpWarmup -Target $target
            $keepalive = Start-CarScopedKeepalive -Target $target
            try {
                if ($session.AuthMode -eq 'sshpass') {
                    $code = Invoke-NativeCommand -FilePath $session.SshpassPath `
                        -ArgumentList (@('-e', $session.SshPath) + $sshArgs) `
                        -PasswordEnvValue $env.Password
                    exit $code
                }
                exit (Invoke-NativeCommand -FilePath $session.SshPath -ArgumentList $sshArgs)
            } finally {
                Stop-CarScopedKeepalive -Process $keepalive
            }
        }

        'ssh' {
            if ($argCount -lt 1) {
                Write-CarError 'ssh 需要至少一个传给 ssh 的参数'
                exit $script:ExitUsage
            }
            $r = Invoke-CarSsh -Session $session -Env $env -Target $target -RemoteArgs @($Arguments) -AllowNonZero
            exit $r.ExitCode
        }
    }
}

if ($MyInvocation.InvocationName -ne '.') {
    Invoke-Main
}
