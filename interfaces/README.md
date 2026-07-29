# ROS2 接口草案

这些 `.msg` 文件只用于冻结视觉到机械臂阶段的数据语义，当前仓库不会构建或发布 ROS2
消息。视觉冻结后，将它们复制到独立 `ament_cmake` 接口包，并补充 `package.xml`、
`CMakeLists.txt` 和 `rosidl_generate_interfaces`。

正式接入要求见 `docs/ros2_interface.md`。在此之前不得从本项目发送运动命令。
