#!/bin/bash
# Record what is needed to debug Nav2 / tag following (MCAP: open it in Foxglove).
#   tools/record_nav_debug.sh          Ctrl+C to stop -> ~/setup_logs/bags/tag_follow_<time>
OUT=~/setup_logs/bags/tag_follow_$(date +%m%d_%H%M%S)
exec ros2 bag record -s mcap --include-hidden-topics -o "$OUT" --topics \
  /tf /tf_static /Odometry /joint_states /swervecontrol/telemetry /rosout \
  /goal_pose /plan /local_plan /behavior_tree_log \
  /navigate_to_pose/_action/status /navigate_to_pose/_action/feedback /follow_path/_action/status \
  /cmd_vel_ctrl /cmd_vel_nav /cmd_vel_web /cmd_vel /swerve_drive_controller/cmd_vel \
  /swerve_drive_controller/odom /e_stop \
  /aruco_detections /aruco/target_pose /aruco/follow_goal /aruco_follower/status \
  /local_costmap/costmap /local_costmap/costmap_updates /local_costmap/published_footprint \
  /global_costmap/costmap /global_costmap/costmap_updates \
  /ground_segmentation/obstacle_points_masked
