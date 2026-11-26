param([switch]$Tour, [int]$Hold = 8)

$Host.UI.RawUI.WindowTitle = "tb3 demo log"
$filter = "goal_navigator|metrics_logger"
$demo = Join-Path $PSScriptRoot "demo.ps1"

$demos = @(
  @{ World = "topo";      Strategy = "gap";     Patrol = "false"; Extra = "start_node:=5 goal_node:=18 timeout:=300"; Legs = 0; Limit = 480 },
  @{ World = "office";    Strategy = "gap";     Patrol = "false"; Extra = "timeout:=200";                             Legs = 0; Limit = 380 },
  @{ World = "cluttered"; Strategy = "gap";     Patrol = "true";  Extra = "";                                         Legs = 2; Limit = 400 },
  @{ World = "maze";      Strategy = "tangent"; Patrol = "false"; Extra = "timeout:=400";                             Legs = 0; Limit = 580 },
  @{ World = "house";     Strategy = "tangent"; Patrol = "false"; Extra = "timeout:=240";                             Legs = 0; Limit = 420 },
  @{ World = "house";     Strategy = "tangent"; Patrol = "false"; Extra = "depth:=true timeout:=999999";              Legs = 0; Limit = 0 }
)

function Wait-Docker {
  docker info *> $null
  if ($LASTEXITCODE -eq 0) { return $true }
  Write-Host "Starting Docker Desktop"
  Start-Process "C:\Program Files\Docker\Docker\Docker Desktop.exe"
  for ($i = 0; $i -lt 36; $i++) {
    Start-Sleep -Seconds 5
    docker info *> $null
    if ($LASTEXITCODE -eq 0) { return $true }
  }
  Write-Host "Docker did not start within 3 minutes"
  return $false
}

function Show-Demo([int]$Limit, [int]$Legs) {
  $shown = 0
  $done = 0
  $start = Get-Date
  while ($true) {
    $lines = @(docker logs tb3demo 2>&1 | ForEach-Object { "$_" } | Where-Object { $_ -match $filter })
    for ($i = $shown; $i -lt $lines.Count; $i++) {
      Write-Host $lines[$i]
      if ($lines[$i] -match "RESULT") { return "done" }
      if ($Legs -gt 0 -and $lines[$i] -match "patrol next goal") {
        $done++
        if ($done -ge $Legs) { return "done" }
      }
    }
    $shown = $lines.Count
    while ([Console]::KeyAvailable) {
      if ([Console]::ReadKey($true).Key -eq "N") {
        Write-Host "Skipped by user"
        return "done"
      }
    }
    if ($Limit -gt 0 -and ((Get-Date) - $start).TotalSeconds -gt $Limit) {
      Write-Host "Time limit reached"
      return "done"
    }
    $running = docker inspect -f "{{.State.Running}}" tb3demo 2>$null
    if ($running -ne "true") {
      Write-Host "Demo container stopped. Check it with: docker logs tb3demo"
      return "stopped"
    }
    Start-Sleep -Seconds 1
  }
}

if ($Tour) {
  if (-not (Wait-Docker)) { exit 1 }
  foreach ($d in $demos) {
    Clear-Host
    $label = if ($d.Extra -match "depth:=true") { ", depth camera on" } else { "" }
    Write-Host "Demo $($d.World), strategy $($d.Strategy)$label. Press N to skip to the next demo"
    for ($try = 1; $try -le 3; $try++) {
      & $demo -World $d.World -Strategy $d.Strategy -Patrol $d.Patrol -Extra $d.Extra -NoPause | Out-Null
      $status = Show-Demo $d.Limit $d.Legs
      if ($status -eq "done") { break }
      if ($try -lt 3) {
        Write-Host "Restarting $($d.World), attempt $($try + 1) of 3"
        Start-Sleep -Seconds 10
      }
    }
    Start-Sleep -Seconds $Hold
  }
  Write-Host ""
  Write-Host "All demos finished. The last one is still open."
  exit 0
}

$last = ""
Write-Host "Waiting for a demo to start"
while ($true) {
  $id = docker inspect -f "{{.Id}}" tb3demo 2>$null
  if ($LASTEXITCODE -eq 0 -and $id -and $id -ne $last) {
    $last = $id
    Clear-Host
    docker logs -f tb3demo 2>&1 | Select-String $filter | ForEach-Object { $_.Line }
    Write-Host ""
    Write-Host "Demo stopped. Waiting for the next one"
  }
  Start-Sleep -Seconds 1
}
