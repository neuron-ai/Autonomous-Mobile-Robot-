# Restaurant Task Manager — Phase 1
ROS 2 Jazzy ament_python package. Dry run only. Stop old controllers and keep physical navigation disconnected.

Extract into /ssd/robot_ws/src, source /opt/ros/jazzy/setup.bash, build with `colcon build --symlink-install --packages-select restaurant_task_manager` from /ssd/robot_ws, source install/setup.bash, then `ros2 launch restaurant_task_manager restaurant.launch.py`.

All topics use std_msgs/msg/String. Inputs: /restaurant/app_cmd, /restaurant/voice_cmd, /restaurant_test/nav_result. Outputs: /restaurant_test/status, /restaurant_test/nav_goal. Goal format: `<request_id> <destination>`. Simulated result: `<request_id> <destination> SUCCESS` or `FAILURE`. Copy the actual request ID for each goal. Monitor status and goals with ros2 topic echo.

Workflow: APP GO_TO_KITCHEN -> simulate kitchen arrival -> APP/VOICE SET_TABLE 1 -> APP/VOICE FOOD_LOADED -> simulate table arrival -> APP/VOICE FOOD_COLLECTED -> simulate HOME_DOCK arrival -> IDLE.

Defaults: tables 1–3, single delivery, starts IDLE assuming at home. No actual motion, database access, backend feedback, timeout, restart recovery or cross-delivery command freshness protection. Maintainer and license metadata are placeholders; review before distribution.
