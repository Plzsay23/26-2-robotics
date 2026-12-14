"""Named test scenarios (same IDs as the report's test record table).

  run.bat tools\run_trial.py --scenario A-01
"""
ARM_HOME = "--arm-home -1.3 -0.4 -0.2 1.4 0 0"   # = so101_pick_place.HOME

SCENARIOS = {
    # ---- R1: LED / wheels / cmd_vel / camera interface check
    "R1-01": dict(start=[0.6, -0.6, 0.0], nodes=["r1_check"], end_on="R1 summary", after=1.0, timeout=60,
                  summary="logs/trials/summary_R1.csv", note="open floor, away from the line"),
    # ---- R2: line following + stop line (no arm in the scene)
    "A-01": dict(start=[0.15, 0.0, 0.0], nodes=["line_follower"], note="nominal start on the line"),
    "A-02": dict(start=[0.10, 0.05, 15.0], nodes=["line_follower"], note="5 cm left of the line, +15 deg"),
    "A-03": dict(start=[0.30, -0.06, -20.0], nodes=["line_follower"], note="6 cm right of the line, -20 deg"),
    "A-04": dict(start=[0.40, 0.0, 80.0], nodes=["line_follower"], note="facing away: line out of view at start (line-lost handling)"),
    "A-05": dict(start=[0.15, 0.0, 0.0], nodes=["line_follower"], sim_args="--arm",
                 note="nominal start, loading zone present (red cube beside the track must not trigger a stop)"),
    # ---- R3: waypoint pick-and-place, Duckiebot parked at the nominal dock pose
    "B-01": dict(nodes=["so101_mode_mux", "so101_pick_place"], node_args="--ros-args -p auto_start:=true",
                 sim_args=f"--arm --dock-bot {ARM_HOME}", end_on="sequence finished", timeout=60,
                 summary="logs/trials/summary_R3.csv", note="fixed initial pose, run 1"),
    "B-02": dict(nodes=["so101_mode_mux", "so101_pick_place"], node_args="--ros-args -p auto_start:=true",
                 sim_args=f"--arm --dock-bot {ARM_HOME}", end_on="sequence finished", timeout=60,
                 summary="logs/trials/summary_R3.csv", note="fixed initial pose, run 2"),
    "B-03": dict(nodes=["so101_mode_mux", "so101_pick_place"], node_args="--ros-args -p auto_start:=true",
                 sim_args=f"--arm --dock-bot {ARM_HOME}", end_on="sequence finished", timeout=60,
                 summary="logs/trials/summary_R3.csv", note="fixed initial pose, run 3"),
    # ---- R6: integrated mission
    "I-01": dict(start=[0.15, 0.0, 0.0], nodes=["so101_mode_mux", "so101_pick_place", "line_follower", "mission_manager"],
                 node_args="--ros-args -p auto_start:=false", sim_args=f"--arm {ARM_HOME}",
                 end_on="MISSION COMPLETE|MISSION FAILED", timeout=120, summary="logs/trials/summary_R6.csv",
                 note="nominal start"),
    "I-02": dict(start=[0.10, 0.05, 15.0], nodes=["so101_mode_mux", "so101_pick_place", "line_follower", "mission_manager"],
                 node_args="--ros-args -p auto_start:=false", sim_args=f"--arm {ARM_HOME}",
                 end_on="MISSION COMPLETE|MISSION FAILED", timeout=120, summary="logs/trials/summary_R6.csv",
                 note="5 cm left, +15 deg"),
    "I-03": dict(start=[0.30, -0.06, -20.0], nodes=["so101_mode_mux", "so101_pick_place", "line_follower", "mission_manager"],
                 node_args="--ros-args -p auto_start:=false", sim_args=f"--arm {ARM_HOME}",
                 end_on="MISSION COMPLETE|MISSION FAILED", timeout=120, summary="logs/trials/summary_R6.csv",
                 note="6 cm right, -20 deg"),
    "I-04": dict(start=[0.5, -0.6, -90.0], nodes=["so101_mode_mux", "so101_pick_place", "line_follower", "mission_manager"],
                 node_args="--ros-args -p auto_start:=false", sim_args=f"--arm {ARM_HOME}",
                 end_on="MISSION COMPLETE|MISSION FAILED", timeout=120, summary="logs/trials/summary_R6.csv",
                 note="failure handling: placed 60 cm off the track facing away -> expect search, stop, LED red"),
    # ---- R4: teleoperation chain without hardware (fake leader). With the real leader, run leader_udp_sender
    #      on the PC that has the arm (see README) and start only mux + teleop + teleop_check here.
    "T-01": dict(nodes=["so101_mode_mux", "so101_teleop", "leader_udp_sender --fake", "teleop_check"],
                 sim_args=f"--arm --dock-bot {ARM_HOME}", end_on="TELEOP CHECK", timeout=60,
                 summary="logs/trials/summary_R4.csv", note="fake leader (sine), mux in teleop mode"),
    # ---- live presentation (run with --gui; stop with Ctrl+C). See docs/presentation_runbook.md
    "DEMO-2": dict(nodes=["so101_mode_mux", "so101_teleop", "so101_pick_place"], sim_args=f"--arm --dock-bot {ARM_HOME}",
                   end_on="", timeout=3600, summary="logs/trials/summary_demo.csv",
                   note="presentation part 2: leader-arm teleop (R4), then waypoint pick-and-place (R3)"),
    "DEMO-4": dict(start=[0.15, 0.0, 0.0], nodes=["so101_mode_mux", "so101_pick_place", "line_follower", "mission_manager"],
                   node_args="--ros-args -p auto_start:=false", sim_args=f"--arm {ARM_HOME}",
                   end_on="MISSION COMPLETE|MISSION FAILED", after=120, timeout=3600, summary="logs/trials/summary_demo.csv",
                   wait_start=True, note="presentation part 4: integrated mission, started with Enter"),
}
