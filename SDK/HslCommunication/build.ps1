# Robot HSL rebuild — NetStandard (dotnet) or Net45 (MSBuild fallback)
$ErrorActionPreference = 'Stop'
$slnRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$deployDir = 'E:\Robot\bin\resource\comm_gateway'
$logDir = 'E:\Robot\bin\resource\cursorlog'
New-Item -ItemType Directory -Force -Path $deployDir, $logDir | Out-Null
$logFile = Join-Path $logDir 'hsl-build.log'

function Write-Log($msg) {
    $line = "$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') $msg"
    Write-Host $line
    Add-Content -Path $logFile -Value $line
}

$dllPath = $null

# Prefer NetStandard when dotnet SDK works
$useDotnet = $false
$dotnet = Get-Command dotnet -ErrorAction SilentlyContinue
if ($dotnet) {
    try {
        $ver = cmd /c "dotnet --version 2>nul"
        if ($LASTEXITCODE -eq 0 -and $ver -match '^\d') { $useDotnet = $true }
    } catch { $useDotnet = $false }
}

if ($useDotnet) {
    $proj = Join-Path $slnRoot 'HslCommunication_NetStandard\HslCommunication_NetStandard.csproj'
    Write-Log "Building NetStandard: $proj"
    & dotnet build $proj -c Release 2>&1 | Tee-Object -FilePath $logFile -Append
    if ($LASTEXITCODE -ne 0) { throw "dotnet build failed with exit code $LASTEXITCODE" }
    $dllPath = Join-Path $slnRoot 'HslCommunication_NetStandard\bin\Release\netstandard2.0\HslCommunication.dll'
} else {
    $proj = Join-Path $slnRoot 'HslCommunication_Net45\HslCommunication_Net45.csproj'
    $msbuild = & "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.Component.MSBuild -find 'MSBuild\**\Bin\MSBuild.exe' 2>$null | Select-Object -First 1
    if (-not $msbuild) { $msbuild = 'MSBuild.exe' }
    Write-Log "dotnet not found; building Net45 via: $msbuild"
    & $msbuild $proj /p:Configuration=Release /v:m 2>&1 | Tee-Object -FilePath $logFile -Append
    if ($LASTEXITCODE -ne 0) { throw "MSBuild failed with exit code $LASTEXITCODE" }
    $dllPath = Join-Path $slnRoot 'HslCommunication_Net45\bin\Release\HslCommunication.dll'
}

if (-not (Test-Path $dllPath)) { throw "Expected output not found: $dllPath" }
Copy-Item $dllPath $deployDir -Force
Write-Log "Copied HslCommunication.dll -> $deployDir"
Write-Log 'Build OK'
