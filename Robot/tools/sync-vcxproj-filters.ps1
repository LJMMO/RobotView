# Sync .vcxproj.filters with .vcxproj — Header Files\<domain> / Source Files\<domain>
$ErrorActionPreference = 'Stop'
$robotRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$logDir = 'E:\Robot\bin\resource\cursorlog'
New-Item -ItemType Directory -Force -Path $logDir | Out-Null
$logFile = Join-Path $logDir 'sync-vcxproj-filters.log'

function Write-Log($msg) {
    $line = "$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') $msg"
    Add-Content -Path $logFile -Value $line
    Write-Host $line
}

function Get-FilterForInclude([string]$include, [string]$itemType) {
    if ($include -match 'RobotDllMain\.cpp$') { return 'Source Files' }
    $root = if ($itemType -eq 'ClCompile') { 'Source Files' } else { 'Header Files' }
    if ($include -match '(?:\.\.\\)?(?:inc|src)\\(.+)\\[^\\]+$') {
        return "$root\$($matches[1])"
    }
    return $root
}

function Get-VcxprojItems([string]$projPath) {
    [xml]$xml = Get-Content $projPath
    $items = @()
    foreach ($group in $xml.Project.ItemGroup) {
        foreach ($node in $group.ChildNodes) {
            if ($node.LocalName -in @('ClCompile', 'ClInclude', 'QtMoc')) {
                $inc = $node.Include
                if ($inc) {
                    $items += [pscustomobject]@{
                        Type    = $node.LocalName
                        Include = $inc
                        Filter  = (Get-FilterForInclude $inc $node.LocalName)
                    }
                }
            }
        }
    }
    return $items
}

function Sync-ProjectFilters([string]$projPath) {
    $projDir = Split-Path $projPath -Parent
    $projName = [IO.Path]::GetFileNameWithoutExtension($projPath)
    $filtersPath = Join-Path $projDir "$projName.vcxproj.filters"

    $items = Get-VcxprojItems $projPath
    if ($items.Count -eq 0) { return }

    $filterPaths = @('Source Files', 'Header Files')
    foreach ($it in $items) {
        if ($filterPaths -notcontains $it.Filter) { $filterPaths += $it.Filter }
    }
    $filterPaths = $filterPaths | Sort-Object -Unique

    $sourceFilesGuid = '{4FC737F1-C7A5-4376-A066-2A32D752A2FF}'
    $headerFilesGuid = '{93995380-89BD-4B04-88EB-625FBE52EBFB}'

    $sb = New-Object System.Text.StringBuilder
    [void]$sb.AppendLine('<?xml version="1.0" encoding="utf-8"?>')
    [void]$sb.AppendLine('<Project ToolsVersion="4.0" xmlns="http://schemas.microsoft.com/developer/msbuild/2003">')
    [void]$sb.AppendLine('  <ItemGroup>')

    foreach ($fp in ($filterPaths | Sort-Object)) {
        $guid = if ($fp -eq 'Source Files') { $sourceFilesGuid }
                elseif ($fp -eq 'Header Files') { $headerFilesGuid }
                else { [guid]::NewGuid().ToString().ToUpper() }
        [void]$sb.AppendLine("    <Filter Include=`"$fp`">")
        [void]$sb.AppendLine("      <UniqueIdentifier>$guid</UniqueIdentifier>")
        if ($fp -eq 'Source Files') {
            [void]$sb.AppendLine('      <Extensions>qml;cpp;c;cc;cxx;def;odl;idl;hpj;bat;asm;asmx</Extensions>')
        }
        if ($fp -eq 'Header Files') {
            [void]$sb.AppendLine('      <Extensions>h;hh;hpp;hxx;hm;inl;inc;xsd</Extensions>')
        }
        [void]$sb.AppendLine('    </Filter>')
    }
    [void]$sb.AppendLine('  </ItemGroup>')

    $headerItems = $items | Where-Object { $_.Type -in @('ClInclude', 'QtMoc') } | Sort-Object Include
    $sourceItems = $items | Where-Object { $_.Type -eq 'ClCompile' } | Sort-Object Include

    if ($headerItems.Count -gt 0) {
        [void]$sb.AppendLine('  <ItemGroup>')
        foreach ($it in $headerItems) {
            [void]$sb.AppendLine("    <$($it.Type) Include=`"$($it.Include)`">")
            [void]$sb.AppendLine("      <Filter>$($it.Filter)</Filter>")
            [void]$sb.AppendLine("    </$($it.Type)>")
        }
        [void]$sb.AppendLine('  </ItemGroup>')
    }

    if ($sourceItems.Count -gt 0) {
        [void]$sb.AppendLine('  <ItemGroup>')
        foreach ($it in $sourceItems) {
            [void]$sb.AppendLine("    <$($it.Type) Include=`"$($it.Include)`">")
            [void]$sb.AppendLine("      <Filter>$($it.Filter)</Filter>")
            [void]$sb.AppendLine("    </$($it.Type)>")
        }
        [void]$sb.AppendLine('  </ItemGroup>')
    }

    [void]$sb.AppendLine('</Project>')
    Set-Content -Path $filtersPath -Value $sb.ToString() -Encoding UTF8
    Write-Log "$projName : $($items.Count) items -> $filtersPath"
}

Get-ChildItem $robotRoot -Filter '*.vcxproj' -Recurse | ForEach-Object {
    Sync-ProjectFilters $_.FullName
}

Write-Log 'Done'
