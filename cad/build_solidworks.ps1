# Compiles BuildSolidWorks.cs with the SOLIDWORKS API files of this PC and runs it. Nothing gets installed.
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$exe = (Get-ItemProperty 'Registry::HKEY_CLASSES_ROOT\SldWorks.Application\CLSID').'(default)'
$server = (Get-ItemProperty "Registry::HKEY_CLASSES_ROOT\CLSID\$exe\LocalServer32").'(default)' -replace '"', '' -replace '(?i)\.exe.*$', '.exe'
$redist = Join-Path (Split-Path -Parent $server) 'api\redist'
$api = 'SolidWorks.Interop.sldworks.dll', 'SolidWorks.Interop.swconst.dll' | ForEach-Object { Join-Path $redist $_ }
foreach ($dll in $api) {
    if (-not (Test-Path $dll)) { throw "SOLIDWORKS API file not found: $dll" }
    [void][Reflection.Assembly]::LoadFrom($dll)
}
Add-Type -Path (Join-Path $here 'BuildSolidWorks.cs') -ReferencedAssemblies $api
[BuildSolidWorks]::Run((Join-Path $here 'solidworks_data.txt'), (Join-Path $here 'solidworks'))
Write-Host "`nDone. The files are in $here\solidworks"
