# 论文/GitHub 调研与视觉收敛协议

## 决策原则

本阶段仅做 RGB-D 离线视觉验证，不连接机械臂。方案依次按错误 `ACCEPT`、安全覆盖率、
P95 位姿误差和 P95 时延收敛。没有人工真值时，报告只能给出暂定排名。

## 研究证据与去留

| 来源 | 本项目用途 | 决策 |
|---|---|---|
| [SAM 2](https://github.com/facebookresearch/sam2) | bbox prompt 分割、未来时序一致性 | 保留；当前 MobileSAM 为轻量基线 |
| [SDM-D](https://github.com/AgRoboticsResearch/SDM-D) / [论文](https://arxiv.org/abs/2411.16196) | 桃类伪标签和轻量蒸馏 | 仅离线标注/训练，不直接决定安全位姿 |
| [OMNI-DC](https://github.com/princeton-vl/OMNI-DC) | 深度孔洞对照 | 生成深度不得参与净空和碰撞判定 |
| [果实形状补全基准](https://arxiv.org/abs/2407.13304) | 借鉴高精度真值和形状指标 | 保留评测方法，不直接迁移模型 |
| [CoRe++](https://github.com/UTokyo-FieldPhenomics-Lab/corepp) | 形状补全误差参考 | 域差异大，暂不进入 V1 在线候选 |
| [FoundationPose](https://github.com/NVlabs/FoundationPose) | 刚体 6D 位姿负对照 | 软袋无稳定 CAD，不采用 |
| [GPD](https://github.com/atenpas/gpd) | 通用两指抓取负对照 | 工具和任务不匹配，不采用 |

引入外部算法前必须记录论文、官方仓库、许可证、提交哈希、权重校验值、依赖环境、
本地结果和淘汰原因；星标数或论文单一指标不能作为选型依据。

## 统一候选（已收敛为单模式，2026-07-29）

所有结果通过 `CandidateEstimator.estimate_modes()` 进入同一个安全管线。调研期曾对比
五种前景模式（`sam` / `hybrid` / `hybrid_dilated` / `hybrid_dbscan` / `depth`），
现已收敛为唯一模式：

- `hybrid_dilated`：MobileSAM 与膨胀后的深度连通域交集，再与实测有效深度相交。

它比严格融合多保留边界实测点，同时没有纯深度方案的大量 ROI 边界黏连；
`hybrid_dbscan` 输出一致但约 35 倍慢，`depth` 边界污染重，`sam` 有效深度约束不足。
其余四模式及其代码（含 sklearn DBSCAN 依赖）已删除。

SAM 缺失时显式输出 `REOBSERVE/mask_unavailable`，禁止静默回退。学习补全
深度不能进入袋径、入口点、行程、工具净空或 `ACCEPT` 判定。

## 本轮实现与实际结果（2026-07-29，轴与参考点重构后）

调研期（2026-07-23）五模式对比：40 帧开发集 322 个检测、215 个置信度不低于 0.5 的
`peach_bag` 目标，暂定首位 `hybrid_dilated`（58 ACCEPT / 87 REOBSERVE / 70 REJECT，
0.82ms），据此收敛为唯一在线模式，旧 StrategyRegistry 多策略体系整体删除。

2026-07-29 按 `docs/grasp_axis_entry_design.md` 完成方向与参考点重构，并扩展为
**两条并列流程线**（同一圆柱剪切工具、同一门控公式）：

- 袋装线 (peach_bag)：袋轴从"重力反方向"改为 **2 点+2 法线圆柱 RANSAC + Eberly
  抛光**（`fitting.py`），SAM 掩膜 2D 主轴校验，重力降级为显式低置信先验；
- 裸果线 (peach_nobag)：**点+法线球 RANSAC 定心定径 + 梗洼定向**（拟合球面径向
  残差 P30 下陷方向 = 果梗方向），梗洼不可见退回重力先验；
- 两线共用：`entry_start = P_bottom − (d_tool + d_s)·axis`（30+40mm，替换固定
  20mm）；ACCEPT 前强制误差预算 `(standoff+travel)·sin(θ_err) ≤ 径向余量`。

重构后同开发集结果（40 帧，双类别共 284 目标）：**57 ACCEPT / 164 REOBSERVE /
63 REJECT，约 36ms/目标**。分线：bag 52/110/53，fruit 5/54/10（2026-07-29 二轮：
极性校正+固定半径剔洼抛光后 fruit 6/60/3，REJECT 由半径膨胀修复回落）。
对比解读：ACCEPT 略降、REOBSERVE 上升是**预期且更诚实**——62 个袋装目标圆柱
拟合不可靠、7 个裸果梗洼不可见（退回重力先验，原先会带着盲区假设直接 ACCEPT）、
168 个目标误差预算不满足；良好拟合的 θ_err P10 ≈ 2.3°。裸果线 REOBSERVE 居多
的三个主因：① SAM 对裸果的空掩膜率 23%（mask_unavailable）；② 单帧梗洼定向
θ 不确定度 5–10°，而 60–85mm 果在 104mm 工具内余量仅 5–15mm、行程 ~165mm，
预算结构上偏紧；③ 梗/萼对极点混淆（24/69 触发重力极性校正）。这与文献结论
一致：Kang 2021 表明 0.4m 近距离二次感知可把角误差从 13.7° 降到 6.5°，
Pan 2023 多帧融合 25.9°→11.5°——**裸果线的正确增益路径是更近视角/多帧/
果梗 2D 关键点标注，而不是放宽门控**。报告中的 `provisional_only=true` 必须保留，
冻结标注集后再依据错误 ACCEPT 的 95% 上界重新定版。
真实机械臂接口尚未连接，当前内参版本仍是 FOV 推导值，必须完成相机和手眼
标定后才能进入 ROS2 实机验证。

## 数据与指标

当前 40 帧只作开发集。正式冻结集最低要求为 300 个独立桃袋目标，覆盖强弱光、叶片/
枝条遮挡、深度孔洞、截断、重叠目标和不同距离；同一物理目标不得跨划分。标注规范见
`data/annotations/README.md`。

报告包括检测召回/误检、mask IoU、袋底/袋颈误差、状态混淆、错误 `ACCEPT`、袋径、
模式间入口点差异和逐阶段时延。工具横向预算为：

```text
入口横向误差P95 + 插入长度 × sin(轴线角误差P95) <= 可用径向余量
```

错误 `ACCEPT` 的 95% 置信上界未低于 1%，或冻结集不足时，不得标记视觉定版。

## 可视化与运行

```bash
bash run.sh
```

GUI 显示收敛单模式（SAM∩膨胀深度）的逐帧结果；彩色区域是原始 SAM，白色轮廓是
实际入模的实测深度前景，青色箭头是袋轴，绿/黄/红对应三态。点击任意桃袋卡片会
重算该目标。只有 ACCEPT 结果进入抓取参考输出。

每次 GUI 修改必须：关闭旧进程 → 修改 → 单测和 3 帧冒烟 → 重启 → 等待首帧完整日志
→ 确认进程仍存活。

```bash
venv/bin/python -m unittest discover -s tests -p 'test_*.py' -v
venv/bin/python -m peach_pose.e2e_validate --limit 3 --output /tmp/e2e_smoke.json
venv/bin/python -m peach_pose.e2e_validate --output e2e_validation.json
```
