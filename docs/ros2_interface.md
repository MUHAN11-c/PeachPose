# ROS2 机械臂阶段接口冻结草案

当前只定义视觉到 ROS2 的边界，不创建控制节点、不连接机械臂、不发送轨迹。

## 输入

- `sensor_msgs/msg/Image`：对齐 RGB 与深度；
- `sensor_msgs/msg/CameraInfo`：实际标定内参，禁止用 FOV 推导值替代实机标定；
- `geometry_msgs/msg/Vector3Stamped`：相机光学系重力方向；
- TF2：带时间戳的 `camera_depth_optical_frame -> robot_base` 变换。

输入不同步、CameraInfo 版本不匹配、TF 不可用或重力无效时输出 `REOBSERVE`。

## 建议消息

```text
# BagGraspCandidate.msg
std_msgs/Header header
string target_id
geometry_msgs/Pose entry_pose
geometry_msgs/Point bag_bottom
geometry_msgs/Point bag_neck
geometry_msgs/Vector3 translation_direction
float32 bag_diameter_upper_m
float32 suggested_travel_m
float32 confidence
uint8 status
uint8 ACCEPT=0
uint8 REOBSERVE=1
uint8 REJECT=2
string[] diagnostic_flags
string strategy_id
string model_version
string calibration_version
string tool_version
```

`BagGraspCandidateArray.msg` 由 `Header` 和候选数组组成。`entry_pose` 的 Z 轴必须等于
`translation_direction`，方向为袋底到袋颈；长度单位为米，姿态为右手系。

## 状态和责任边界

- `ACCEPT` 未来可进入 MoveIt 碰撞检查，但仍不是执行许可；
- `REOBSERVE` 请求下一帧/换视角，不向规划器提供目标；
- `REJECT` 不得隐式换策略；
- 感知节点只发布参考位姿，不生成关节轨迹、不调用控制器；
- 只有冻结主策略允许发布 `ACCEPT`，实验策略只发布诊断。

进入实机阶段前必须完成视觉冻结、CameraInfo/手眼/TCP 标定版本化、TF 时间同步测试，
并依次经过 shadow、台架和低速机械臂验证。离线最优不能直接视为实机最优。
