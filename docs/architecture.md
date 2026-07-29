# PeachPose 桃姿 架构导读

PeachPose 桃姿：基于 Azure Kinect RGB-D，用**单一路线**估计桃子袋体的 2D/3D 抓取参考位姿。

本文档负责鸟瞰；就地细节见各模块中文教程级注释。

---

## 1. 项目目标

在果园/台架场景下，从单帧（或可再观测的）RGB-D + YOLO 检测出发，输出：

- **2D**：袋底/袋颈/抓取参考像素、前景 mask、状态码  
- **3D**：入口起点 `entry_start`、姿态 `R=[Xg,Yg,Zg]`、建议行程等  

供下游机械臂做圆柱套袋工具的接近与插入。

---

## 2. 收敛感知管线（唯一路线，2026-07-29 定版）

```mermaid
flowchart LR
  A[RGB-D + YOLO] --> B[① YOLO 检测]
  B --> C[② MobileSAM 分割]
  C --> D[③ SAM掩膜 ∩ 膨胀深度连通域]
  D --> E[④ 实测深度几何拟合 + 工具安全门控]
  E --> F[BagGrasp2D + BagGraspReference3D]
```

| 步骤 | 含义 | 主要代码 |
|------|------|----------|
| ① | 检测 `peach_bag` / `peach_nobag` | `inference.InferenceEngine`、模型 `model/best.pt` |
| ② | bbox prompt 分割 | `inference.InferenceEngine`、`model/mobile_sam.pt` |
| ③ | 收敛前景：SAM ∩ 膨胀深度连通域（hybrid_dilated） | `candidates.CandidateEstimator` |
| ④ | 双线几何：袋装=圆柱RANSAC定轴；裸果=球拟合+梗洼定向；统一误差预算门控 | `pipeline.py`（两个 Pipeline 类）+ `fitting.py` |

核心几何（详见 `docs/grasp_axis_entry_design.md`）：

- **袋装线 (peach_bag)**：2 点+2 法线圆柱 RANSAC 定套入轴 → Eberly 抛光；
  SAM 掩膜 2D 主轴校验；重力为显式低置信降级（必 REOBSERVE）
- **裸果线 (peach_nobag)**：点+法线球 RANSAC 定心定径 → 拟合球面径向残差
  下陷方向（梗洼）定套入轴；梗洼不可见 → 重力显式降级
- **两线共用**：`entry_start = P_bottom − (d_tool + d_s)·axis`；
  ACCEPT 前强制误差预算 `(standoff+travel)·sin(θ_err) ≤ 径向余量`

铁律：几何与安全判定**只使用传感器实测深度**；学习式/补全深度不得参与袋径、
入口点、行程、工具净空或 `ACCEPT` 判定；SAM 缺失时显式输出
`REOBSERVE/mask_unavailable`，禁止静默回退到纯深度。

入口 GUI：`./run.sh` → `inspector.main_window`。

---

## 3. 目录与模块职责

```
peach_pose/
├── contracts.py      # 输入输出契约、工具几何、圆柱套入计算
├── inference.py      # YOLO/SAM 懒加载；CUDA 调用加锁
├── candidates.py     # 收敛前景模式的统一入口 (GUI 与批量验证共用)
├── pipeline.py       # 单目标实测深度几何与工具安全门控
├── fitting.py        # 法线估计 / 球RANSAC / 圆柱RANSAC + Eberly 抛光
├── validation.py     # 离线真值加载与指标累计
├── e2e_validate.py   # 批量端到端验证及 JSON/Markdown 报告
├── depth.py          # Open3D 点云转换 (可视化用)
├── visualization.py  # 非阻塞 Open3D 窗口与圆柱工具几何体
└── inspector/        # PySide6 数据集浏览器 (main_window 唯一 GUI 入口)
```

---

## 4. 数据合约与状态机

**输入** `BagObservation`：对齐 RGB-D、内参 `camera_K`、`detections`、可选 `gravity_hint`。

**输出** `BagGrasp2D` / `BagGraspReference3D`：均带 `status` 与诊断字段。

**三态门控**（由 `pipeline.py` 安全管线判定）：

```mermaid
stateDiagram-v2
  [*] --> Evaluate
  Evaluate --> REJECT: 深度不可用/前景歧义等硬失败
  Evaluate --> REOBSERVE: 深度偏弱或点稀疏等软失败
  Evaluate --> ACCEPT: 门控通过
  REOBSERVE --> [*]: 请求下一帧
  REJECT --> [*]: 本帧不可用
  ACCEPT --> [*]: 可交给规划
```

工具套入约束见 `ToolGeometry` / `compute_entry_start` / `compute_travel_range`：

`P_entry_start = P_bottom - entry_standoff × Z_tool`

---

## 5. 坐标系

**相机系（ROS optical）**

| 轴 | 含义 |
|----|------|
| Xc | 图像右方 |
| Yc | 图像下方 |
| Zc | 相机前方 |

**抓取系（右手）**

| 轴 | 含义 |
|----|------|
| Zg | 袋底 → 袋颈（插入/接近轴） |
| Xg | ⊥Zg 平面内宽度主方向 |
| Yg | Zg × Xg |

深度图常见单位为 **毫米（uint16）**；反投影前 **/1000 转为米**。针孔：

\[
X=(u-c_x)Z/f_x,\quad Y=(v-c_y)Z/f_y,\quad Z=Z
\]

---

## 6. 推荐阅读顺序

1. `contracts.py` → `pipeline.py` → `candidates.py`  
2. `inference.py` → `validation.py` → `e2e_validate.py`  
3. `depth.py` → `visualization.py` → `inspector/*` → 包根 `__init__.py`

---

## 7. 启动与模型

```bash
./run.sh
# 或
PYTHONPATH=".:$PYTHONPATH" python3 -m peach_pose.inspector.main_window
```

依赖：`pip install -r requirements.txt`；若存在 `venv/`，`run.sh` 会自动激活。

| 文件 | 用途 |
|------|------|
| `model/best.pt` | YOLO：`peach_bag=0`, `peach_nobag=1` |
| `model/mobile_sam.pt` | MobileSAM 分割 |

外部算法采用/淘汰决策见 `references/README.md` 与 `references/evidence.json`。
