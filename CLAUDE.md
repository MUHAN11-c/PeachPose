# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

PeachPose 桃姿 — 桃树果实 RGB-D 位姿感知系统，用于自主桃子采摘机器人。基于 Azure Kinect RGB-D 相机，通过 YOLO 检测 + MobileSAM 分割 + 实测深度几何拟合，输出 2D/3D 抓取位姿。

本项目已收敛为**唯一路线**（2026-07-29），旧多策略体系（registry/strategies/geometry/foreground/pointcloud）已删除。

## 启动命令

```bash
# 启动 GUI 数据集浏览器（主要入口）
sudo apt-get install -y libxcb-cursor0
./run.sh

# 或手动
PYTHONPATH=".:$PYTHONPATH" python3 -m peach_pose.inspector.main_window

# 依赖安装
pip install -r requirements.txt
```

`run.sh` 自动激活 `venv/`（如存在），否则使用系统 Python。

## 核心架构

### 收敛感知管线

```
RGB-D → ①YOLO检测 → ②MobileSAM分割 → ③SAM掩膜 ∩ 膨胀深度连通域(hybrid_dilated)
      → ④按类别路由的两条几何线(同一圆柱剪切工具+同一门控) → 2D/3D抓取位姿(三态)
           ├─ peach_bag(0):  圆柱RANSAC定轴 + Eberly抛光
           └─ peach_nobag(1): 球拟合定心定径 + 梗洼定向
```

核心几何（详见 `docs/grasp_axis_entry_design.md`）：袋装线套入轴 = 2点+2法线圆柱 RANSAC（重力仅作显式低置信降级，必 REOBSERVE）；裸果线 = 点+法线球 RANSAC 定心定径 + 拟合球面径向残差下陷方向（梗洼）定向。两条线共用：`entry_start = P_bottom − (d_tool+d_s)·axis`；ACCEPT 前强制误差预算 `(standoff+travel)·sin(θ_err) ≤ 径向余量`。

铁律：几何与安全判定**只使用传感器实测深度**；学习式/补全深度不得参与袋径、入口点、行程、工具净空或 ACCEPT 判定；SAM 缺失时显式输出 `REOBSERVE/mask_unavailable`，禁止静默回退。

### 关键模块

| 模块 | 职责 |
|------|------|
| `contracts.py` | 数据合约：`BagObservation`（输入）、`BagGrasp2D`/`BagGraspReference3D`（输出）、`ToolGeometry`（工具几何参数）、`compute_entry_start`/`compute_travel_range` |
| `inference.py` | `InferenceEngine`：YOLO + SAM 懒加载、线程安全（`threading.Lock` 序列化所有 CUDA 调用） |
| `candidates.py` | `CandidateEstimator`：收敛前景模式的统一入口（GUI 与批量验证共用），`estimate_modes()` 返回 hybrid_dilated 单模式结果 |
| `pipeline.py` | `RobustBagPosePipeline`：单目标实测深度几何（圆柱 RANSAC 定轴/袋底/袋颈/袋径）与工具安全门控 + 误差预算，不依赖 GUI/Open3D/Torch |
| `fitting.py` | 拟合原语：有序深度图法线估计、点+法线球 RANSAC + 几何 LM 抛光、2点+2法线圆柱 RANSAC + Eberly 轴向抛光 |
| `validation.py` | 离线真值加载（JSONL）与指标累计（错误 ACCEPT 95% 上界等） |
| `e2e_validate.py` | 批量端到端验证入口，输出 JSON + Markdown 报告 |
| `depth.py` | Open3D 点云转换（仅可视化用；反投影在 pipeline 内部完成） |
| `visualization.py` | `O3DWindow`（QTimer 驱动非阻塞 Open3D 窗口）、圆柱工具/抓取坐标系几何体 |

### 子包

- **`inspector/`** — PySide6 GUI：`main_window.py`（`PeachInspector` 主窗口，唯一 GUI 入口，键盘翻图/双线结果/3D 可视化）、`config.py`（相机内参、数据集路径、类别定义）、`models.py`（`PeachResult` 展示快照）、`sphere_ref.py`（球体拟合可视化参考）

### 数据合约状态机

所有输出（2D/3D）带三态状态：`ACCEPT`（门控通过）、`REOBSERVE`（不稳定，请求下一帧）、`REJECT`（深度不可用/前景歧义）。由 `pipeline.py` 的安全管线判定，只有 ACCEPT 进入抓取参考输出。

### 坐标系

相机坐标系（ROS optical frame）：Xc=图像右方，Yc=图像下方，Zc=相机前方。抓取坐标架：Zg=袋体轴线（底→颈），Xg=宽度最大主方向，Yg=Zg×Xg（右手系）。深度图 uint16 毫米，反投影前 /1000 转米。

### 模型文件

- `model/best.pt` — YOLO 检测模型（类别：`peach_bag`=0, `peach_nobag`=1）
- `model/mobile_sam.pt` — MobileSAM 分割模型

## 验证

```bash
venv/bin/python -m unittest discover -s tests -p 'test_*.py' -v
venv/bin/python -m peach_pose.e2e_validate --limit 3 --output /tmp/e2e_smoke.json
venv/bin/python -m peach_pose.e2e_validate --output e2e_validation.json
```

每次 GUI 修改必须：关闭旧进程 → 修改 → 单测和 3 帧冒烟 → 重启 → 等待首帧完整日志 → 确认进程仍存活。

## 参考文档

- `docs/architecture.md` — 架构导读
- `docs/research_and_validation.md` — 调研去留与验证协议
- `docs/ros2_interface.md` — ROS2 接口冻结草案（未连接机械臂）
- `references/README.md` + `references/evidence.json` — 外部算法采用/淘汰决策索引（本地 PDF/仓库副本已移除）
