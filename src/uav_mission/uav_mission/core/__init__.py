"""ROS-independent mission logic: maps, planning, path following, safety and metrics.

Nothing in this package imports rclpy, so every module can be unit-tested without
the simulator (NFR-5, NFR-11).
"""
