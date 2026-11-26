$ErrorActionPreference = 'Stop'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET/Framework64/v4.0.30319/csc.exe'
$output = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..\RobotPainterCNC.exe'))
$source = Join-Path $PSScriptRoot 'Launcher.cs'
$arguments = @('/nologo', '/target:winexe', '/platform:x64', '/optimize+', "/out:$output",
    '/reference:System.Windows.Forms.dll', '/reference:System.Drawing.dll',
    '/reference:System.Management.dll', $source)
& $compiler @arguments
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
