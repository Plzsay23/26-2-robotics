# Stop this project's processes: ROS 2 nodes (run.bat -m robotics_final.*) and the simulator (sim\run_sim.py).
Get-CimInstance Win32_Process -Filter "Name='python.exe' OR Name='kit.exe'" |
  Where-Object { $_.CommandLine -match '-m robotics_final\.|run_sim\.py' } |
  ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue; "stopped $($_.ProcessId)" }
