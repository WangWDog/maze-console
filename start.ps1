$ErrorActionPreference='Stop'
$url='http://127.0.0.1:8786'
$work=(wsl.exe -d Ubuntu-24.04 --cd '~' -- pwd).Trim()+'/ros/turtlebot4_warehouse_ws/maze_lab'
$env:MAZE_LAB=$work
function Test-MazeConsole {
    try { return (Invoke-RestMethod "$url/state" -TimeoutSec 2).app -eq 'maze-console-v1' }
    catch { return $false }
}
if (-not (Test-MazeConsole)) {
    wsl.exe -d Ubuntu-24.04 --cd $work -- true
    $python=Join-Path $env:USERPROFILE 'anaconda3\python.exe'
    if(-not (Test-Path $python)){ $python='python.exe' }
    $backend=Start-Process -FilePath $python -WorkingDirectory $PSScriptRoot -ArgumentList @('server.py') -WindowStyle Hidden -PassThru -RedirectStandardError "$PSScriptRoot\console-error.log"
    for($i=0;$i -lt 5;$i++) {
        Start-Sleep -Milliseconds 450
        if(Test-MazeConsole){break}
        if($backend.HasExited){break}
    }
}
if(-not (Test-MazeConsole)){throw 'Maze server unavailable. Check WSL Ubuntu-24.04 and port 8786.'}
if($args -notcontains '-NoBrowser'){ Start-Process $url }
Write-Output $url
