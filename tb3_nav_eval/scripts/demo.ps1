param([string]$World = "cluttered", [string]$Strategy = "gap", [string]$Patrol = "true", [string]$Extra = "", [switch]$NoPause)
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
docker rm -f tb3demo 2>$null | Out-Null
docker run -d --name tb3demo `
  -e DISPLAY=:0 -e WAYLAND_DISPLAY=wayland-0 -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir -e QT_QPA_PLATFORM=xcb `
  -v /run/desktop/mnt/host/wslg/.X11-unix:/tmp/.X11-unix -v /run/desktop/mnt/host/wslg:/mnt/wslg `
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro `
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA `
  -v "$root/tb3_nav_eval:/ws/src/tb3_nav_eval" -v "$root/results:/ws/results" `
  tb3-gz-jazzy bash -c "source /opt/ros/jazzy/setup.bash && cd /ws && colcon build && source install/setup.bash && ros2 launch tb3_nav_eval navigate.launch.py world:=$World strategy:=$Strategy gui:=true patrol:=$Patrol exit_on_finish:=false timeout:=3600 results_dir:=/ws/results/demo $Extra"

if (-not $NoPause) { pause }