# One-time SDK trim for Robot — logs to cursorlog/hsl-sdk-trim.log
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$logDir = 'E:\Robot\bin\resource\cursorlog'
New-Item -ItemType Directory -Force -Path $logDir | Out-Null
$logFile = Join-Path $logDir 'hsl-sdk-trim.log'

function Log($msg) {
    $line = "$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') $msg"
    Write-Host $line
    Add-Content -Path $logFile -Value $line
}

Log "Trim start: $root"

# Backup count before
$before = (Get-ChildItem $root -Recurse -File -ErrorAction SilentlyContinue | Measure-Object).Count
Log "Files before: $before"

# Top-level removals
$removeDirs = @(
    'HslCommunication_Java',
    'HslCommunication_Python',
    'HslCommunication_Net35',
    'HslCommunication_NetCoreApp',
    'HslCommunication_Net45.Test',
    'TestProject',
    'Download',
    'Help',
    'imgs'
)
foreach ($d in $removeDirs) {
    $p = Join-Path $root $d
    if (Test-Path $p) {
        Remove-Item $p -Recurse -Force
        Log "Removed directory: $d"
    }
}

# Auto-update folder (Chinese name)
Get-ChildItem $root -Directory | Where-Object { $_.Name -like '*更新*' -or $_.Name -eq '软件自动更新' } | ForEach-Object {
    Remove-Item $_.FullName -Recurse -Force
    Log "Removed directory: $($_.Name)"
}

# Single files
$removeFiles = @('HslCommunication.sln', 'chmHelper.shfbproj', 'README.md')
foreach ($f in $removeFiles) {
    $p = Join-Path $root $f
    if (Test-Path $p) {
        Remove-Item $p -Force
        Log "Removed file: $f"
    }
}

# docs — keep only Robot subset
$docsDir = Join-Path $root 'docs'
if (Test-Path $docsDir) {
    Get-ChildItem $docsDir -File | Where-Object { $_.Name -notin @('Chinese.md', 'ModbusTcp.md', 'Siemens.md') } | ForEach-Object {
        Remove-Item $_.FullName -Force
        Log "Removed doc: $($_.Name)"
    }
}

# Net45 — Controls / Instrument / WinForms UI not used by NetStandard or Robot gateway
$net45 = Join-Path $root 'HslCommunication_Net45'
foreach ($sub in @('Controls', 'Instrument')) {
    $p = Join-Path $net45 $sub
    if (Test-Path $p) {
        Remove-Item $p -Recurse -Force
        Log "Removed Net45/$sub"
    }
}
Get-ChildItem (Join-Path $net45 'BasicFramework') -Filter 'Form*' -ErrorAction SilentlyContinue | Remove-Item -Force
Remove-Item (Join-Path $net45 'LogNet\View') -Recurse -Force -ErrorAction SilentlyContinue
foreach ($f in @('SoftAnimation.cs', 'SoftAuthorize.cs', 'SoftPainting.cs')) {
    $p = Join-Path $net45 "BasicFramework\$f"
    if (Test-Path $p) { Remove-Item $p -Force; Log "Removed BasicFramework/$f" }
}

# Strip Controls/Instrument/WinForms from Net45 csproj
$csproj = Join-Path $net45 'HslCommunication_Net45.csproj'
if (Test-Path $csproj) {
    $xml = Get-Content $csproj -Raw
    $stripPatterns = @(
        'Controls\\[^"]+',
        'Instrument\\[^"]+',
        'BasicFramework\\Form[^"]+',
        'BasicFramework\\SoftAnimation\.cs',
        'BasicFramework\\SoftAuthorize\.cs',
        'BasicFramework\\SoftPainting\.cs',
        'LogNet\\View\\[^"]+'
    )
    foreach ($pat in $stripPatterns) {
        $xml = [regex]::Replace($xml, "\s*<Compile Include=`"$pat`"[^>]*>\s*(?:<SubType>[^<]+</SubType>\s*)?(?:<DependentUpon>[^<]+</DependentUpon>\s*)?</Compile>\s*", "`n")
        $xml = [regex]::Replace($xml, "\s*<Compile Include=`"$pat`"[^/]*/>\s*", "`n")
        $xml = [regex]::Replace($xml, "\s*<EmbeddedResource Include=`"$pat`"[^>]*>\s*(?:<DependentUpon>[^<]+</DependentUpon>\s*)?</EmbeddedResource>\s*", "`n")
    }
    Set-Content -Path $csproj -Value $xml -Encoding UTF8
    Log 'Patched HslCommunication_Net45.csproj (removed Controls/Instrument/WinForms)'
}

# Clean build artifacts (will rebuild)
Get-ChildItem $root -Recurse -Directory -Filter 'bin' -ErrorAction SilentlyContinue | ForEach-Object {
    Remove-Item $_.FullName -Recurse -Force -ErrorAction SilentlyContinue
    Log "Removed bin: $($_.FullName)"
}
Get-ChildItem $root -Recurse -Directory -Filter 'obj' -ErrorAction SilentlyContinue | ForEach-Object {
    Remove-Item $_.FullName -Recurse -Force -ErrorAction SilentlyContinue
    Log "Removed obj: $($_.FullName)"
}

$after = (Get-ChildItem $root -Recurse -File -ErrorAction SilentlyContinue | Measure-Object).Count
Log "Files after: $after (removed $($before - $after))"
Log 'Trim complete'
