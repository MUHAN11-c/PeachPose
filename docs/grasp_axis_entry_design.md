# 剪切抓取核心设计：方向（套入轴）与参考位置（entry_start）

> 2026-07-29。依据：`references/notes_fitting_algorithms.md`、`references/notes_pose_papers.md`。
> **本文只两件事：① 套入轴方向 axis 怎么估准；② 直线运动前的参考位置 entry_start 怎么定。**
> 二者是剪切抓取（圆柱套入→内部断梗）成败的核心，其余皆为支撑。

---

## ★ 核心一：套入轴方向 axis

### 最终形式

```
主估：  圆柱 RANSAC（2 点+2 法线，半径夹紧 [25, 50]mm）→ Eberly 抛光轴向
校验：  SAM 掩膜 2D 主轴反投影，夹角 > 25° 降置信
降级：  圆柱内点率不足 → 重力先验（置信度封顶 0.4，显式 flag）
决胜：  袋底/袋颈判别用重力 + 跨帧一致性（防 180° 对极点混淆）
```

### 主估算法（clean-room 自写 ~40 行，PCL `SACMODEL_CYLINDER` 同款构造）

```
输入：袋体实测点云 {p_i} + 法线 {n_i}（深度图邻域叉积估计，统一朝向相机）
循环 N 次：
  1. 采样 2 点 (p₁,n₁), (p₂,n₂)，要求 n₁ ∦ n₂
  2. 轴方向   a = (n₁ × n₂) / |n₁ × n₂|              ← 圆柱法线必 ⊥ 轴
  3. 投影到 ⊥a 平面：p' = p − (p·a)a，n' = n − (n·a)a   （3D 圆柱 → 2D 圆）
  4. 圆心 = 两射线交点：[n'₁ | −n'₂](α,β)ᵀ = p'₂ − p'₁
     半径   r = |p'₁ − (p'₁ + α·n'₁)|
  5. model check：r ∈ [25, 50]mm 之外直接丢弃（袋 Ø60–85mm 先验）
  6. 计内点（|径向距离 − r| ≤ 3mm），保留内点最多的假设
抛光：内点集上跑 Eberly 圆柱拟合精化轴向（vendor cylinder_fitting/fitting.py, BSD-3）
      半径另做几何重估 r = mean(d_i)（Eberly 代数残差有 ~1.9mm 系统性半径偏差）
输出：axis = a，axis_confidence = f(内点率, 残差)，axis_source = "cylinder_ransac"
```

### 为什么是它（理论依据，详见 §附A）

- 圆柱面上任意点的法线垂直轴线 → 两个法线即可定轴，**最小采样仅 2 点**
- 纸袋 ≈ 锥台/圆柱，与空心圆柱工具**同构**：内点率和残差天然就是轴向置信度
- 实测：Eberly 抛光轴向误差 **0.24°**（120° 弧、σ=1.5mm）
- 反面：全局 PCA 对近回转体**退化**（ROG-Grasp 论证），重力假设实测差 50pp 成功率（Ye 2025）

---

## ★ 核心二：入口参考位置 entry_start

### 最终形式

```
entry_start = P_bottom − (d_tool + d_s) · axis

  P_bottom : 袋底 = 点云在 axis 上投影的 P90 分位带中位（沿拟合轴，非重力轴）
  d_tool   : 工具几何决定（套入行程 + 刀刃偏移，来自 ToolGeometry）
  d_s      : 防碰撞安全裕量 30–50mm（文献基准 5cm，Yao ICRA 2025）
```

**entry_start 不是目标点，是末段直线的起点**（ROG-Grasp `p = c + δn`；Yao pre-grasp
后退 5cm；Gürsoy 的 d_v+d_s 分解）。固定 20mm standoff 废止。

### ★ ACCEPT 前的强制误差预算门控

```
径向余量   c = D_inner/2 − r_bag − clearance_min        （= 52 − r_bag − 5 mm）
末端横偏   δ = (d_tool + d_s + travel) × sin(θ_err)
放行条件   入口横向误差P95 + δ ≤ c        否则 → REOBSERVE（换视角可改善，非 REJECT）

θ_err 估计：单帧取拟合残差的保守代理；多帧取轴向分歧角 P95
量级示例：c = 20mm、行程 150mm → θ_max ≈ 7.6°
```

依据：指向误差传播 `δ = L·sinθ`；盲接近实测茎漂移 2cm 必败（Cuevas-Velasquez）；
容差 = 机械余量 + 末端感知修正（Xiong 2019）。**θ_err 超预算且重观测无效时，按
Harvey 反面教材绝不硬对齐噪声轴** → `REOBSERVE/axis_unreliable`。

---

## 三态门控（与方向和参考位置联动）

| 态 | 判据 | 承诺精度档位 |
|----|------|-------------|
| ACCEPT | 原有判据 + axis_confidence 过阈 + **误差预算通过** + 底/颈跨帧一致 | 5–8°（Li 2018、Kang 局部 0.4m） |
| REOBSERVE | 轴仅来自先验 / 多帧分歧 > arcsin(c/L) / 预算不满足 / mask 截断 | 重观测后 ~11°（Pan、Yao、Kang） |
| REJECT | 净空失败 / 点数不足 / 遮挡 >1/2 截面 | 放弃转下一目标（Li 2018 Sec.3.3） |

新增诊断字段：`axis_source`、`axis_confidence`、`axis_disagreement_deg`、
`error_budget_mm`、`approach_occlusion_count`。

---

## 支撑层（服务于两个核心）

### S1. 法线估计（轴与拟合的前置）

有序深度图邻域叉积估法线，统一朝向相机。法线是实测深度的一阶派生量，不违反
"只用实测深度"铁律；它把采样点从 2D 球壳约束升级为 1D 射线约束。

### S2. 球拟合升级（桃子参考，sphere_ref）

```
1 点+法线 RANSAC（c = p − r₀·n，半径固定/夹紧 [25,45]mm）→ 内点几何 LM 抛光（3 DOF 球心）
Kasa 降级为初始化。实测 45° 球冠半径误差 1.75mm vs Kasa 4.86mm。
```

### S3. 袋底/袋颈与袋径

投影到**拟合轴**：P90/P10 分位带 → 底/颈；横向 P95×2 → 袋径上界
（背面遮挡时是观测下界，覆盖差只给 REOBSERVE）。

### S3b. 裸果线（peach_nobag，已实现 2026-07-29）

同一圆柱剪切工具的第二条流程线（`pipeline.RobustFruitPosePipeline`）：

- **定心定径**：点+法线球 RANSAC（半径夹紧 [25,45]mm）+ 几何 LM 抛光；
- **套入轴 = 梗方向**：拟合球面 Fibonacci 方向扫描，径向残差 P30 下陷最深的
  方向帽（≥1.5mm、≥12 点）——桃果梗附着处凹陷是植物学形态事实，零标注局部
  几何原语（与 ROG-Grasp"局部结构优于全局启发式"同思想）；
- 梗洼不可见 → 重力先验（置信封顶 0.4，必 REOBSERVE）；
- 参考点：bottom = 球心 − r·axis（远离梗端起套），neck = 球心 + r·axis（梗端）；
- entry/行程/净空/误差预算与袋装线**完全同式**。
- 已知局限：梗洼浅/背对相机时定向不可靠（`axis_orientation_uncertain`），
  根治需二期"果梗 2D 关键点"标注（Kok 2024 路线）。

### S4. 接近舷侧角（ROS2 阶段预留）

绕 axis 每 15° 一档候选 + swept-volume 自由空间检查（Magistri Sec. III-C）。

---

## 实施顺序

| 步 | 内容 | 验证（40 帧开发集） |
|----|------|---------------------|
| ① | 法线 + 球拟合升级（S1、S2） | 合成球冠单测 + 拟合成功率对比 |
| ② | **圆柱 RANSAC 定轴 + 校验降级链（核心一）** | 新旧轴夹角分布、axis_source 分布、三态迁移 |
| ③ | **entry 分解 + 误差预算门控（核心二）** | ACCEPT→REOBSERVE 迁移率、error_budget 分布 |
| ④ | 二期：袋颈扎口 2D 类别 → 颈端平面 SVD 定轴；多帧融合（25.9°→11.5°） | 需标注 |

---

## 附A：方向估计的理论推导（核心一）

**圆柱法线 ⊥ 轴**：圆柱面 `(p−C)·a = 0` 截面上任意点的法线位于 ⊥a 平面内
（法线 = 径向方向），故两不平行法线叉积即轴方向。

**为什么局部结构优于全局 PCA**（ROG-Grasp 论证）：最小二乘平面拟合
`min_{‖n‖=1} Σ(q_i·n)² = min nᵀ(QᵀQ)n` 是瑞利商问题 → 最小奇异向量 = 法线。
近球形/近回转体的全局分解中最大特征值与其余接近（退化、方向对噪声敏感）；
局部平面/圆柱结构各向异性强，最小奇异值显著小 → 方向良态。

**半径夹紧的作用**：O(1) 剪掉 r→∞/r→0 的退化假设；注入"袋 Ø60–85mm"先验使
"大圆柱吞离群点"的假共识不可能；极限情形即固定半径，最小采样数与方差同步下降。

## 附B：球拟合的理论推导（S2）

**射线约束**：球面法线 `n = (p−c)/r` → `c = p − r·n`；半径固定最小采样 1 点，
RANSAC 迭代数 `N = log(1−p)/log(1−w^k)`：k=4→72 次，k=1→7 次。

**固定半径降方差**：Fisher 信息 `F = (1/σ²)JᵀJ`，`J_i = [u_iᵀ, 1]`。小球冠上
`u_i` 挤在窄锥内，前三列与半径列近线性相关 → 近奇异，半径与球心沿帽轴分量
方差爆炸（"半径和深度一起漂"）。固定半径 = 删除最病态方向，条件数
O(α⁻⁴)→O(α⁻²)，CRLB 严格下降。

**Kasa 的系统性偏差**：最小化 `Σ(2rδ+δ²)²`，`E[δ²]=σ²>0` → 偏向小半径 O(σ²)
偏差，小帽上主导误差（实测其 std 极小 = 偏差非抖动）。

## 附C：不采用项

- pip 装 pyransac3d 当黑盒（无法线/固定半径，仍要改源码）→ vendor 改写
- cylinder-ransac 复制代码（无 LICENSE + 叉积未归一化 bug）→ clean-room 自写
- DeepSDF 形状补全（工程成本高，二期备选）
- 单目深度网络补 3D（违反"只用实测深度"铁律）

## 附D：参考文献（精读笔记见 references/）

ROG-Grasp（01，局部平面 SVD + p=c+δn）｜Magistri 2024（02，绕轴候选+切割点=轴向
极值）｜Pan 2023（03，多帧 25.9°→11.5°）｜Kok 2024（04，180° 尾部风险）｜
Yao 2025（05，pre-grasp 5cm + 拨叶重观测）｜Kang 2021（06，0.4m 精感知
13.7°→6.5° + 安全锥）｜Lehnert 2018 Harvey（07，候选打分+失败重试+反面教材）｜
Li 2018（08，对称面打分 ~7°）｜Sapkota 2025（09，pose line）｜Ye 2025
（OBB 梗向，成功率 +50pp）

## 附E：核心审查记录（2026-07-29，对照参考资料）

**核心一（轴方向）——通过，两点留痕**

- 圆柱 RANSAC + Eberly 的实现与 notes_fitting 的实测结论一致（合成 0.24°）；
  θ_err 代理（atan2(2·rms, 袋长)）是合成噪声标定，真实 Kinect 噪声 + FOV 推导
  内参下实际角不确定度更大——维持 provisional 状态，冻结标注集后重标定。
- 袋/果两线 `axis_orientation_uncertain` 语义不同（袋：|轴·重力|<0.3 近水平可疑；
  果：梗洼朝下可疑），系刻意设计，已在代码注释标明。
- 审查发现：误差预算未含 **K 矩阵标定不确定度**（当前 K 为 FOV 推导值，
  `CALIBRATION_VERSION=azure-fov-derived-v0-not-robot-calibrated`），系统性尺度
  误差会同时偏置 P_bottom 与 entry_start——实机标定前不进入 ROS2 验证，
  与 ros2_interface.md 的要求一致。

**核心二（entry_start）——通过**

- `entry = P_bottom − (d_tool+d_s)·axis` 与 ROG-Grasp `p=c+δn`、Yao pre-grasp 5cm、
  Gürsoy d_tool+d_s 分解同构；d_s=40mm 在文献 30–50mm 区间内。
- 误差预算 δ=(standoff+travel)·sinθ 与径向余量（袋径上界为保守值）比较，方向正确。

**坐标系——通过，矩阵列序已双重核验**

- 相机系 ROS optical（X 右 Y 下 Z 前），重力默认 [0,1,0]=+Y 向下，一致。
- 抓取系 `R=[Xg,Yg,Zg]` 列向量：`_frame()` 中 `Yg = cross(Zg, Xg)`，与 contracts
  文档 `Yg = Zg × Xg` 一致；`Xg×Yg = Zg`（x⊥axis 且单位），det(R)=+1 右手系 ✓。
- ROS2 草案"entry_pose 的 Z 轴必须等于 translation_direction"——R 第三列即轴 ✓。
- 3D 可视化坐标架（袋底/行程终点 4×4 齐次变换）与圆柱金环（entry=TCP）、
  灰环（行程终点）的几何语义与 contracts 一致 ✓。

**可视化审查与精简（同日完成）**

- 移除：全场景点云窗口（每帧重建 ~90 万点，重且对核心验收信息量低）；
  安全结果表（单行，与决策标签完全重复）；图例块（与提示文字重复）。
- 保留：RGB+深度叠加（白轮廓=入模前景、青箭头=袋轴投影）、决策标签、
  卡片列表、双 3D 窗口（ROI 扩大 / ROI 滤波+拟合：球体参考+圆柱工具+双坐标架）。
- `update_3d_windows` 改为按存在的窗口更新，不再硬编码三窗格。
