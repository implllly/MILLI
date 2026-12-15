Push-Location -LiteralPath $PSScriptRoot
try {
$ErrorActionPreference='Stop';$bin='C:\Windows\Microsoft.NET\Framework64\v4.0.30319';$dst=Join-Path $PSScriptRoot 'bin';[void](New-Item -ItemType Directory -Path $dst -Force); $exe=Join-Path $dst MILLI-Progress.exe
& "$bin/csc.exe" /nologo /target:winexe /optimize+ /codepage:65001 "/r:$bin\WPF\PresentationCore.dll" "/r:$bin\WPF\PresentationFramework.dll" "/r:$bin\WPF\WindowsBase.dll" "/r:$bin\System.Xaml.dll" "/r:$bin\System.Web.Extensions.dll" /resource:Widget.xaml,Widget.xaml "/out:$exe" Dashboard.cs
if ($LASTEXITCODE -ne 0) {throw "Build failed"}
$root = Split-Path -Parent $PSScriptRoot
$state = Join-Path $dst 'status.json'
if (-not (Test-Path -LiteralPath $state)) {
    Copy-Item -LiteralPath (Join-Path $root 'status.example.json') -Destination $state
}
Copy-Item -LiteralPath (Join-Path $root 'Set-MilliProgress.ps1') -Destination $dst -Force
Write-Output $exe

} finally {Pop-Location}
