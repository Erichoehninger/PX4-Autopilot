<#
.SYNOPSIS
    Executa a bancada real de simulação 3× Pixhawk (PX4 SITL + Ethernet Virtual) via WSL2.
.EXAMPLE
    .\run_tmr_bench.ps1 --test all
    .\run_tmr_bench.ps1 --test steady,cable_cut,kill_leader
    .\run_tmr_bench.ps1 --interactive
    .\run_tmr_bench.ps1 --build --test all
#>
param(
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$BenchArgs
)

if (-not $BenchArgs -or $BenchArgs.Count -eq 0) {
    $BenchArgs = @("--test", "all")
}

$RepoWin = (Resolve-Path $PSScriptRoot).Path
$Drive = $RepoWin.Substring(0, 1).ToLower()
$Rest = $RepoWin.Substring(2).Replace("\", "/")
$RepoWsl = "/mnt/$Drive$Rest"

$EscapedArgs = ($BenchArgs | ForEach-Object { "'" + ($_ -replace "'", "'\\''") + "'" }) -join " "
$Cmd = "cd '$RepoWsl' && python3 tools/tmr_sitl_bench/tmr_bench.py $EscapedArgs"

Write-Host "[run_tmr_bench] Executando em WSL2 (root para switch virtual br-tmr + netns)..." -ForegroundColor Cyan
wsl -u root -e bash -c $Cmd
exit $LASTEXITCODE
