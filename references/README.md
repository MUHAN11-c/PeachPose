# 参考文献与代码参考（决策索引）

> 2026-07-29 更新：本项目已收敛为单一路线（YOLO → MobileSAM → SAM∩膨胀深度 →
> 实测深度几何 + 工具安全门控）。同日针对"剪切抓取的轴线方向与入口参考点"完成
> 深度调研，关键论文 PDF 与算法仓库已下载/克隆到本地，精读笔记两份。
> 采用/淘汰结论以 `references/evidence.json` 为准。
>
> 审查标准：完整理论 → 实验设计 → 验证消融 → 可复现代码

## 精读笔记（先看这里）

| 文件 | 内容 |
|------|------|
| `notes_fitting_algorithms.md` | 球/圆柱拟合理论（Kasa 偏差、点+法线 RANSAC、固定半径 Fisher 分析、Eberly 圆柱）+ 四仓库许可证与实测数据 |
| `notes_pose_papers.md` | 9 篇位姿论文精读（轴线方向 / entry_start / 三态门控的可迁移做法 + 误差预期表） |

## 论文 (`papers/`)

| # | 文件 | 用途 |
|---|------|------|
| 01 | ROG-Grasp 2026 (arXiv 2606.00449) | 局部平面 SVD 定方向、p=c+δn 参考点 |
| 02 | Magistri 2024 RA-L | 形状补全定轴、绕轴候选+自由空间、切割点=轴向极值点 |
| 03 | Pan 2023 IROS (hortimapping) | 多帧融合定轴的量化收益 (25.9°→11.5°) |
| 04 | Kok 2024 COMPAG | 抗遮挡圆检测、2D 关键点→3D 方向、180° 尾部风险 |
| 05 | Yao 2025 ICRA (arXiv 2409.17389) | pre-grasp 后退 5cm、拨叶重观测决策模板 |
| 06 | Kang 2021 (arXiv 2112.04363) | 全局→0.4m 局部二次精感知 (13.7°→6.5°)、安全锥 |
| 07 | Lehnert 2018 Harvey (arXiv 1810.11920) | 候选姿态效用打分+失败重试、失败模式统计 |
| 08 | Li 2018 Sensors 18(9):3083 | 候选对称面+可见性打分工对称轴 (~7°) |
| 09 | Sapkota 2025 (arXiv 2410.19846) | YOLO 双关键点 pose line 定 2D 轴 |

## GitHub 项目 (`github/`)

| 目录 | 许可证 | 用途 | 决策 |
|------|--------|------|------|
| `pyRANSAC-3D/` | Apache-2.0 | RANSAC 球拟合骨架 | vendor 改写（加 1点+法线采样/固定半径） |
| `circle-fit/` | MIT | Taubin/Pratt/LM 结构 | 参考其 lm() 抛光结构；2D 圆可直接用 |
| `cylinder_fitting/` | BSD 3-Clause | Eberly 圆柱精修 | vendor `fitting.py`（114 行）抛光轴向 |
| `cylinder-ransac/` | ⚠️ 无 LICENSE | USAC 圆柱（有 bug） | 仅借鉴公开方法，clean-room 自写 |

## 早期调研去留（2026-07-23 记录，本地副本未保留）

| 来源 | 决策 | 原因 |
|------|------|------|
| SAM 2 | 保留研究方向 | MobileSAM 为当前轻量基线 |
| SDM-D | 仅离线标注/训练 | 不直接决定安全位姿 |
| OMNI-DC / LingBot-Depth | 禁止参与安全几何 | 生成深度不得参与安全判定 |
| CoRe++ | 排除（二期可再评估） | 域差异大 |
| FoundationPose | 排除 | 软袋无稳定 CAD |
| GPD | 排除（负对照） | 工具不匹配 |

引入外部算法前必须记录论文、官方仓库、许可证、提交哈希、权重校验值、依赖环境、
本地结果和淘汰原因（格式见 `evidence.json`）；星标数或论文单一指标不能作为选型依据。
在线候选必须通过 `peach_pose.e2e_validate` 的本地冻结集验证。
