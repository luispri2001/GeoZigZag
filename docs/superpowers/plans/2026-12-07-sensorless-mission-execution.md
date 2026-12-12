# Plan: Sensorless Mission Execution

> Historical planning record. Use the [developer guide](../../../README.md) for current setup and Git workflow.

1. Add a regression test asserting that the disabled-camera description removes
   camera/depth sensors but preserves the robot frames, drive, IMU and GNSS.
2. Run the new test and confirm it fails against the current overlay.
3. Add a default-on launch argument, conditionally remove camera/depth sensors
   in the overlay, and skip the depth-noise adapter when disabled.
4. Run focused tests and review the isolated diff.
5. Launch a fresh simulation in an isolated ROS/Gazebo domain and output path;
   bind a new mission attempt to the fresh odometry origin.
6. Record and validate the execution rosbag, compare Odom against the route,
   and update the Phase 2 experiment protocol and handoff.
