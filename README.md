# PeachPose 桃姿

桃子采摘机器人的 RGB-D 视觉感知包：Azure Kinect RGB-D → YOLO 检测 → MobileSAM 分割
→ 实测深度几何拟合 → 圆柱剪切工具的 2D/3D 抓取参考位姿（三态安全门控）。

**状态**：离线视觉验证阶段（`provisional_only`），未连接机械臂；相机内参为 FOV 推导值，
实机前必须完成相机与手眼标定（见 `docs/ros2_interface.md`）。

## 感知管线

```
RGB-D → ①YOLO(best.pt) → ②MobileSAM → ③SAM掩膜 ∩ 膨胀深度连通域(hybrid_dilated)
      → ④按类别路由（同一圆柱剪切工具 + 同一安全门控）
           ├─ peach_bag(0):  2点+2法线圆柱RANSAC定轴 + Eberly抛光
           └─ peach_nobag(1): 点+法线球RANSAC定心定径 + 梗洼定向
      → ⑤ entry_start = P_bottom − (d_tool+d_s)·axis
           ACCEPT前强制误差预算 (standoff+travel)·sin(θ_err) ≤ 径向余量
```

铁律：几何与安全判定**只使用传感器实测深度**；学习式/补全深度不得参与任何安全量；
任何一步不可靠都显式输出 `REOBSERVE` + 诊断 flag，禁止静默回退。

## 安装与运行

```bash
pip install -r requirements.txt        # 或使用项目内 venv/
sudo apt-get install -y libxcb-cursor0 # GUI 所需（Linux）

./run.sh                               # 启动数据集浏览 GUI（唯一 GUI 入口）
```

## 验证

```bash
venv/bin/python -m unittest discover -s tests -p 'test_*.py' -v     # 单元测试
venv/bin/python -m peach_pose.e2e_validate \
    --output e2e_validation.json                                     # 批量端到端验证
```

当前 40 帧开发集结果（双类别 284 目标）：57 ACCEPT / 164 REOBSERVE / 63 REJECT，
分线 bag 52/110/53、fruit 6/60/3（无人工真值，安全代理排名，详见
`docs/research_and_validation.md`）。

## 项目结构

```
peach_pose/   # 算法包
├── contracts.py           # 数据合约（输入/输出/工具几何/套入计算）
├── inference.py           # YOLO + MobileSAM 推理（懒加载、CUDA 锁）
├── candidates.py          # 收敛前景统一入口（按类别路由两条线）
├── pipeline.py            # 两条几何管线（袋装/裸果）+ 三态安全门控
├── fitting.py             # 法线估计 / 球RANSAC / 圆柱RANSAC + Eberly 抛光
├── validation.py          # 离线真值加载与指标累计
├── e2e_validate.py        # 批量端到端验证（JSON + Markdown 报告）
├── depth.py               # Open3D 点云转换（可视化用）
├── visualization.py       # 非阻塞 Open3D 窗口与几何体
└── inspector/             # PySide6 GUI（main_window + config/models/sphere_ref）

data/dataset/              # RGB-D 数据集（rgb/ + depth/）
data/annotations/          # 标注规范与示例
model/                     # best.pt (YOLO)、mobile_sam.pt (MobileSAM)
interfaces/                # ROS2 消息草案（未启用）
docs/                      # 架构、验证协议、核心设计、ROS2 接口
references/                # 论文 PDF、算法仓库、精读笔记、决策索引
tests/                     # 单元测试（22 个）
```

## 文档索引

- `docs/architecture.md` — 架构导读
- `docs/grasp_axis_entry_design.md` — **核心设计：套入轴方向与入口参考点**（理论推导+审查记录）
- `docs/research_and_validation.md` — 调研去留与验证协议
- `docs/ros2_interface.md` — ROS2 接口冻结草案
- `references/README.md` + `evidence.json` — 外部算法采用/淘汰决策索引
- `references/notes_fitting_algorithms.md` / `notes_pose_papers.md` — 精读笔记
