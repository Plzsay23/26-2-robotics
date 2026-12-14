#!/usr/bin/env bash
# Rehearsal of presentation part 2 without hardware (Git Bash, used by Claude for testing):
# DEMO-2 scene -> fake leader teleop 20 s -> stop sender -> switch mux to waypoint -> start pick-and-place.
export MSYS_NO_PATHCONV=1
cd /c/ysj/TA/robotics_final || exit 1
R='C:\ysj\TA\robotics_final\run.bat'
rm -rf logs/trials/DEMO-2
cmd /c "$R tools\\run_trial.py --scenario DEMO-2" > logs/rehearse_demo2.out 2>&1 &
until grep -q 'so101_teleop.*listening' logs/rehearse_demo2.out 2>/dev/null; do sleep 3; done
sleep 5
cmd /c "$R -m robotics_final.leader_udp_sender --fake --seconds 20" > logs/rehearse_sender.out 2>&1
sleep 2
cmd /c "$R tools\\ros2.py call /so101/set_mode/waypoint"
cmd /c "$R tools\\ros2.py call /so101/pick_place/start"
until grep -q 'sequence finished' logs/rehearse_demo2.out 2>/dev/null; do sleep 3; done
grep -E 'mode ->|set_mode|teleop cmd|sequence finished|dropping' logs/rehearse_demo2.out | sed 's/.*\]: //' | head -12
powershell -NoProfile -ExecutionPolicy Bypass -File tools/kill_nodes.ps1
