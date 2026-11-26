$ErrorActionPreference = 'Stop'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$output = Join-Path $root 'PaintSlicer.exe'
$launcher = Join-Path $root 'CNChandiling\WindowsLauncher\Launcher.cs'
$source = Join-Path $PSScriptRoot 'SlicerWindow.cs'
$slicer = Join-Path $PSScriptRoot 'slicer.py'
$moveit = Join-Path $PSScriptRoot 'moveit_link.py'
$model = Join-Path $root 'ChatGPT\CNC-Painter-Astra-Handoff26.11.2026\kinematics\model.py'
$arguments = @('/nologo', '/target:winexe', '/platform:x64', '/optimize+', '/main:SlicerProgram',
    "/out:$output", '/reference:System.Windows.Forms.dll', '/reference:System.Drawing.dll',
    '/reference:System.Management.dll', "/resource:$slicer,slicer.py",
    "/resource:$moveit,moveit_link.py", "/resource:$model,model.py", $launcher, $source)
& $compiler @arguments
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
