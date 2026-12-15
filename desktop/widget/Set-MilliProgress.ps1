[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidateNotNullOrEmpty()][string]$Current,
    [Parameter(Mandatory)][ValidateNotNullOrEmpty()][string]$Note,
    [ValidateRange(0,10000)][int]$Done,
    [string]$Iteration,
    [string[]]$Steps,
    [switch]$Reopen
)
$ErrorActionPreference = 'Stop'
$utf8 = New-Object System.Text.UTF8Encoding($false)
$file = Join-Path $PSScriptRoot 'status.json'
$history = Join-Path $PSScriptRoot 'iterations.jsonl'
$gate = New-Object System.Threading.Mutex($false, 'Local\MILLI_Progress_Update')
$owned = $false
try {
    try { $owned = $gate.WaitOne(5000) }
    catch [System.Threading.AbandonedMutexException] { $owned = $true }
    if (-not $owned) { throw 'Another iteration is still writing.' }
    $previous = [IO.File]::ReadAllText($file)
    $old = ConvertFrom-Json -InputObject $previous
    if (-not $Iteration) { $Iteration = $old.iteration }
    if (-not $Steps) { $Steps = $old.steps }
    if (-not $PSBoundParameters.ContainsKey('Done')) { $Done = $old.done }
    if ($Steps.Count -eq 0 -or $Done -gt $Steps.Count) { throw 'Invalid completed step count.' }
    if ($Iteration -eq $old.iteration -and $Done -lt $old.done -and -not $Reopen) {
        throw 'Use -Reopen when a completed step requires more work.'
    }
    $status = [ordered]@{
        iteration=$Iteration
        done=$Done
        current=$Current
        steps=$Steps
        note=$Note
        updated=(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')
    }
    $line = (ConvertTo-Json -InputObject $status -Depth 5 -Compress) + [Environment]::NewLine
    if (-not (Test-Path -LiteralPath $history)) {
        [IO.File]::AppendAllText($history,$previous.Trim()+[Environment]::NewLine,$utf8)
    }
    $temp = $file+'.'+[guid]::NewGuid().ToString('N')+'.new'
    [IO.File]::WriteAllText($temp,$line,$utf8)
    [IO.File]::Replace($temp,$file,$file+'.last')
    [IO.File]::AppendAllText($history,$line,$utf8)
    Write-Output ("{0}  {1}/{2}  {3}%  {4}" -f $status.updated,$Done,$Steps.Count,[Math]::Round(100*$Done/$Steps.Count),$Current)
} finally {
    if ($owned) { $gate.ReleaseMutex() }
    $gate.Dispose()
}
