# 形状拟合算法开源实现精读笔记（球 / 圆柱）

> 用途：桃采摘机器人感知管线升级参考。目标场景：Azure Kinect RGB-D，
> 单侧球冠点云上的桃子球拟合（现 `inspector/sphere_ref.py` 为 Kasa+MAD），
> 以及袋状目标（近似锥台/圆柱，Ø60–85mm）的圆柱轴线拟合。
> 管线铁律：只用传感器实测深度；numpy/OpenCV/scipy 优先，避免重依赖。
>
> 调查日期：2026-07-29。所有仓库克隆于 `references/github/`（`git clone --depth 1`，只读）。
> 实测脚本：`/tmp/test_sphere_fit.py`、`/tmp/test_cylinder_circle.py`（未污染项目，
> 未安装任何包，用 `sys.path` 直接加载克隆源码，解释器为项目 venv 的 Python 3.12.3，
> numpy 2.5.1 / scipy 1.18.0）。

---

## 0. 克隆结果与许可证总览

| 仓库 | 版本 / 最近提交 | 克隆 | LICENSE | 核心依赖 | 核心代码规模 |
|---|---|---|---|---|---|
| leomariga/pyRANSAC-3D | v0.6.1，2026-07-28（活跃） | ✅ | **Apache-2.0**（`LICENSE`） | 仅 numpy | `pyransac3d/` 约 1015 行；`sphere.py` 141 行，`cylinder.py` 155 行 |
| AlliedToasters/circle-fit | v0.2.1，2023-05-05 | ✅ | **MIT**（`LICENSE`） | numpy + scipy | 单模块 `circle_fit.py` 594 行（8 种算法） |
| xingjiepan/cylinder_fitting | v1.1.4，2017-06-22（停更，算法不过时） | ✅ | **BSD 3-Clause**（`license.txt`） | 核心仅 numpy + scipy（`setup.py` 里 pytest/matplotlib 为多余声明） | `fitting.py` 114 行；全包 230 行 |
| EnricoBarbieri1997/cylinder-ransac | 2024-06-21 | ✅ | ⚠️ **无 LICENSE 文件** → 法律上默认"保留所有权利"，**不可直接复制代码进项目**，只可阅读思路后自行实现 | 核心 numpy；仓库 requirements 另列 pyransac3d/open3d/matplotlib（仅 demo 用） | USAC 框架 `usac/`+`utils/` 约 720 行，全仓约 1000 行 |

四个仓库全部克隆成功，无失败记录。PyPI 验证：`pip download pyransac3d --no-deps`
成功取得 `pyransac3d-0.6.0-py3-none-any.whl`（下载到 `/tmp/pipdl/`，未安装）。

---

## 1. 球拟合理论

### 1.1 Kasa 代数法 vs Taubin/Pratt vs 几何正交距离最小二乘：偏差来源

记球面隐函数 `F(p; c, r) = ||p-c||² - r²`，几何残差 `δ_i = ||p_i-c|| - r`。
三族方法的区别只在"最小化什么"：

**Kasa（代数法，项目现用）**。把 `F=0` 线性化为 `2p·c + t = |p|²`（`t = r²-|c|²`），
普通最小二乘解 `[2p, 1][c; t] = [|p|²]`。它最小化的实际是

```
Σ F_i² = Σ (2rδ_i + δ_i²)²        （因为 F = (r+δ)² - r² = 2rδ + δ²）
```

偏差有两个来源：

1. **残差非线性项 `δ_i²`**：`E[δ²] = σ² > 0`，使 `F_i` 的期望不为零，
   系统性地把拟合拉向"更小半径"。Chernov（*Circular and Linear Regression*，2011）
   的经典结论：Kasa 拟合偏向小圆，**本质偏差为 O(σ²) 且系数随弧段减小急剧放大**；
   Taubin/Pratt 的本质偏差为 0（到 O(σ⁴) 阶），Kanatani 的 HyperLSQ 更是设计为零本质偏差。
2. **小球冠上设计矩阵病态**：`A = [2p, 1]`。当所有点落在半角 α 的球冠上时，
   点近似共面，`A` 的列近似满足该平面方程 → 最小奇异值 ~ O(α²)，
   正规方程条件数 ~ O(α⁻⁴) 量级放大噪声，球心沿"帽轴"方向几乎不可观测，
   沿轴滑移数毫米而代数残差几乎不变。噪声还经过 `|p|²` 列进入右端项，
   呈现与 `|p|` 相关的异方差结构，OLS 完全无视这一点。

**Taubin / Pratt（代数法的归一化修正，circle-fit 实现）**。几何距离的一阶近似是
`d_i ≈ |F_i| / |∇F_i|`。Taubin 直接最小化 `ΣF_i² / Σ|∇F_i|²`（广义特征值问题，
SVD 一次求解，无迭代）；Pratt 加约束求解（圆锥系数约束 `b²+c²-ad=1` 型的广义特征问题，
代码里就是 `Binv` 矩阵）。二者消去了 Kasa 的首阶偏差项，仍保持闭式、无迭代。
circle-fit 里还有 HyperLSQ（Kanatani，零本质偏差）和 KMH（一致估计）。

**几何正交距离最小二乘（MLE）**。直接最小化 `Σ(||p_i-c|| - r)²`。
各向同性高斯噪声下的最大似然估计：偏差只剩所有方法共有的曲率偏差 ≈ σ²/(2R)，
方差达到 Cramér-Rao 下界。代价是需要迭代（circle-fit 的 `lm()` 是
Levenberg-Marquardt，全参数空间 (a,b,R)）和初值——惯例是用 Taubin/Pratt 出初值再抛光。

**一句话**：Kasa 快而闭式但"代数偏差 + 小帽病态"双重打击；Taubin/Pratt 同成本消首阶偏差；
几何 LS 精度上限最高但要迭代。工程惯例：代数法出初值 → 几何法抛光。

### 1.2 RANSAC 球：4 点采样 vs "点+法线" 1–2 点采样

**4 点最小采样（pyRANSAC-3D `sphere.py`）**。4 个不共面点唯一确定球：
把球方程写成 5×5 行列式并沿首行展开子式 M11…M15（PGP2X 论文形式），

```
center = (M12/2M11, -M13/2M11, M14/2M11),   r² = |c|² - M15/M11
```

然后以 `| ||p-c|| - r | ≤ thresh` 计内点，取内点最多的假设。
特点：鲁棒（理论耐受 ~50% 离群），但结果只由"最好的一次采样"决定，
没有噪声平均——**干净数据上方差反而大于最小二乘**（本笔记 §4 实测证实）。
所需迭代数 `N = log(1-p)/log(1-w^k)`（w=内点率，k=采样点数，p=成功概率）：

| w=0.5, p=0.99 | k=4 | k=2 | k=1 |
|---|---|---|---|
| 迭代数 N | **72** | **16** | **7** |

**点+法线采样（推导）**。球面上点 p 处的外法线即 `n = (p-c)/||p-c|| = (p-c)/r`，故

```
c = p - r·n        ← 射线约束：球心必在"过 p 沿 -n 方向、距离 r"的射线上
```

- **半径已知（固定 r）**：1 个点+法线直接给出球心，最小采样从 4 降到 **1**。
- **半径未知**：2 个点+法线。由 `c = p₁ - r·n₁ = p₂ - r·n₂` 得 `r(n₁-n₂) = p₁-p₂`，
  两边点乘 `(p₁-p₂)`：

  ```
  r = |p₁-p₂|² / ((n₁-n₂)·(p₁-p₂))
  ```

  （3 个标量方程 1 个未知量，多余分量一致性即现成的 sample check；
  实际两射线一般异面，取两直线最近点作最小二乘交点即可。）

法线可从有序深度图邻域叉积估计（仍属"传感器实测深度"派生量，不违反管线铁律）。
除了迭代数骤降，法线还把每个样本从"2D 球壳约束"升级为"1D 射线约束"，
小球冠上病态显著缓解——同样点数的假设方差小得多。

### 1.3 固定半径只估球心（3 DOF）为什么方差更小

Fisher 信息角度：几何拟合中每个点的残差 Jacobian 行为 `J_i = [u_iᵀ, 1]`，
其中 `u_i = (p_i-c)/r` 为单位方向向量，`F = (1/σ²)JᵀJ`，`Cov ≥ σ²(JᵀJ)⁻¹`（CRLB）。
球冠半角 α 小时，`u_i` 全部挤在一个窄锥内，`u_i ≈ ū` 近似常向量
→ `J` 的前三列与全 1 的半径列**近似线性相关** → `JᵀJ` 近奇异，
`Var(r̂)` 与"球心沿帽轴分量"的方差同时爆炸且强负相关（这正是 Kasa/几何法
在小帽上"半径和深度一起漂"的机理）。

把 `r` 固定为先验值 `r₀`（桃子半径一致性极好，项目注释即 25–45mm）：

- `J` 退化为 3 列 `u_iᵀ`，那个与全 1 列纠缠的最差方向被**整列删除**，
  `F_c = (1/σ²)Σu_iu_iᵀ` 条件数从 ~O(α⁻⁴) 降到 ~O(α⁻²)；
- 等价于给模型注入一条无限精度的先验测量，CRLB 严格下降（信息矩阵加半正定项）；
- 估计器本身也变得极简单：`ĉ = mean(p_i - r₀·n_i)`（有法线时）或对 3 参数做几何 LS。

条件数角度一句话：**待估参数每少一个弱可观方向，噪声被放大的通道就少一个**；
固定半径消掉的恰是小球冠上最坏的那个方向。同理"半径夹紧"是把无限精度先验
放松为均匀先验，收益略小但无需确切知道 r。

---

## 2. 圆柱拟合理论

### 2.1 PCL 风格"2 点 + 2 法线"最小采样求轴线

方法出处：PCL `SACMODEL_CYLINDER` 同款构造；CloudCompare issue #1237 有公开推导；
cylinder-ransac 的 `CylinderFromPointsWithNormalsModelGeneration` 是其 Python 实现。

推导：圆柱面上任意点的法线都 ⊥ 轴线，故两个不平行法线给出轴方向

```
a = (n₁ × n₂) / |n₁ × n₂|
```

把两点两法线投影到 ⊥a 的平面（`p' = p - (p·a)a`，`n' = n - (n·a)a`），
3D 圆柱退化为 2D 圆，圆心是两射线 `p'_i + t_i·n'_i` 的交点：

```
[n'_1 | -n'_2] (α, β)ᵀ = p'_2 - p'_1   →   center = p'_1 + α·n'_1,   r = ||p'_1 - center||
```

最小采样仅 **2 个点**（无法线方法 PCL 要 2 点+各自法线、纯点法则需更多点且病态）。
配套 sample check：`n₁ ∦ n₂`（近平行时叉积趋零，假设退化）。

⚠️ cylinder-ransac 该实现的两个缺陷（若要借鉴务必注意）：
`orthogonal_direction = np.cross(n1, n2)` **未归一化**就直接用于投影公式
`p - (p·d)d`（该公式仅当 `|d|=1` 时才是正交投影，`|n₁×n₂|=sinθ≠1` → 数学上错误）；
验证阈值 `0.1` 硬编码在 `point_distance_from_cylinder_axis.py`。叠加上无 LICENSE，
正确做法是**照方法自行重写**（clean-room，约 30–60 行），不是复制。

### 2.2 Eberly 几何距离圆柱拟合（xingjiepan/cylinder_fitting）

实现 David Eberly《Fitting 3D Data with a Cylinder》(geometrictools.com)。
参数化：轴方向 `w`（单位向量，球坐标 θ,φ 两个自由度）+ 轴上一点 C + 半径 r。
关键技巧是**消元**：固定 w 后，令投影矩阵 `P = I - wwᵀ`、`Y_i = P·X_i`，
目标函数退化为投影平面内的"类 Kasa"二次型

```
G(w) = Σ (|Y_i|² - ū - 2·Y_i·v)²,   ū = mean|Y_i|²
v = C(w) = Â·Σ|Y_i|²Y_i / tr(Â·A),   A = ΣY_iY_iᵀ,  Â = S·A·Sᵀ (S 为 w 的反对称矩阵)
r(w) = sqrt( mean( (C-X_i)·P·(C-X_i) ) )
```

C 和 r 对 w 有闭式解，于是 5 维问题变成 **2 维无约束优化**，
代码用 Powell 法 + 3 个多起点 `(0,0), (π/2,0), (π/2,π/2)` 防局部极小。

优点：近几何精度（轴向极准，实测 120° 弧、σ=1.5mm 时轴向误差 0.24°）；
纯 numpy+scipy；114 行单文件；BSD 许可可直接 vendor。
缺点/注意：
- 目标函数是**平方距离差**（`d_i²-r²` 型）而非纯正交距离，属代数残差，
  部分弧段上**半径有系统性偏差**（实测 120° 弧、σ=1.5mm：半径误差均值 1.86mm
  而标准差仅 0.30mm——典型的偏差主导）。建议轴向用 Eberly、半径随后用
  `mean(d_i)` 或几步几何 LM 重估修正；
- 无离群鲁棒性，必须套 RANSAC 或只喂分割后的内点；
- 数据近共面（`tr(Â·A)→0`）时退化；迭代法，成本高于闭式解（但点数 ≤1k 时无感）。

### 2.3 半径夹紧（radius limits）在 RANSAC 中的作用

USAC 框架里的 model_check 步骤、PCL 的 `setRadiusLimits` 同款机制：
假设生成后、评分前，**半径落在 [r_min, r_max] 之外直接丢弃**。作用：

1. **剪枝退化假设**：近平行法线 / 近共线采样会产生 r→∞ 或 r→0 的病态模型，
   夹紧以 O(1) 成本避免对垃圾假设做全点云验证（验证是最贵的一步）；
2. **注入先验**：袋 Ø60–85mm → r∈[30, 42.5]mm，夹紧 [25, 50]mm 后
   "巨大圆柱吞掉所有离群点"的假共识在数学上不可能出现；
3. **极限情形即固定半径**：先验从区间退化为点时，最小采样数进一步下降
   （球：4 点 → 1 点+法线），迭代数与方差同步下降（见 §1.3）。

---

## 3. 各仓库可移植性评估

| 仓库 | 许可证可否商用/修改 | 能否直接 import | 移植到本项目 numpy 风格的工作量 |
|---|---|---|---|
| pyRANSAC-3D | Apache-2.0 ✅（含专利授权，保留 NOTICE 即可） | ✅ 已实测（`sys.path` 加载源码 import 成功；PyPI wheel 0.6.0 也可下载）。纯 numpy，无移植障碍 | 直接用 ≈ 0.5 天（适配 thresh 单位 m/mm、固定随机种子）；但要加"法线采样 + 固定/夹紧半径"需在其 ~50 行循环骨架上自改，合计 0.5–1 天 |
| circle-fit | MIT ✅ | ✅ 已实测 taubinSVD/prattSVD/hyperLSQ/lm 全部可跑（numpy+scipy 项目 venv 已有）。但**仅 2D 圆** | 2D 用法零成本（如圆柱截面圆拟合）；把 Taubin/Hyper 思想推广到 3D 球需自己写 ≈ 1 天（非必须，见 §5 推荐） |
| cylinder_fitting | BSD-3 ✅（保留版权头） | ✅ 已实测 `fitting.py` import + 拟合成功 | vendor 单文件 `fitting.py`（114 行）≈ 1–2 小时；向量化 + 包 API + 半径几何重估 ≈ 0.5 天 |
| cylinder-ransac | ⚠️ **无 LICENSE，默认保留所有权利——不可复制代码** | 技术上可跑（核心仅 numpy），法律上不建议作为依赖 | 照公开方法（CloudCompare #1237 / PCL）clean-room 重写 2点+2法线生成器 + 半径夹紧 ≈ 60–80 行、0.5–1 天；其 USAC 框架本身过度工程，本项目不需要 |

补充观察：

- pyRANSAC-3D 的 `Cylinder` 类 docstring 里作者自述
  "does NOT present good results on real data"（3 点采样、无数法线、无数半径夹紧），
  圆柱不要用它。
- cylinder-ransac 的"9 点一般二次曲面"模型（`cylinder_from_points.py`）
  拟合的不保证是圆柱（任意 quadric），仅学术对照价值。
- circle-fit 的 `lm()` 展示了教科书式 LM 几何抛光写法（30 行），
  移植到 3D 球/圆柱的几何抛光可直接照此结构。

---

## 4. 实测数据（项目 venv，未安装任何包）

环境：Python 3.12.3，numpy 2.5.1，scipy 1.18.0；
pyransac3d 经 `sys.path` 从 `references/github/pyRANSAC-3D` 加载（v0.6.1 源码）；
对照组为项目现有 `peach_pose/inspector/sphere_ref.py`（Kasa+MAD）。

### 4.1 球拟合：pyransac3d RANSAC vs 项目 Kasa+MAD

设置：真值球心 (10, -20, 800)mm、半径 35mm；各向同性高斯噪声 σ=1.5mm
（Azure Kinect 中近距离量级）；球冠朝向相机；500 点/次；每场景 20 次重复；
RANSAC 参数 thresh=4mm、maxIteration=1000；Kasa 用项目原函数（半径窗 20–60mm）。

| 场景 | 方法 | 球心误差 mm (mean±std) | 半径误差 mm (mean±std) | 失败 |
|---|---|---|---|---|
| 半球 90°，0% 离群 | RANSAC | 0.92 ± 0.48 | 0.51 ± 0.28 | – |
| | Kasa+MAD | **0.45 ± 0.19** | **0.10 ± 0.09** | 0/20 |
| 球冠 60°，0% 离群 | RANSAC | **1.47 ± 0.68** | **0.97 ± 0.61** | – |
| | Kasa+MAD | 2.21 ± 0.51 | 1.51 ± 0.37 | 0/20 |
| 小球冠 45°，0% 离群 | RANSAC | **2.28 ± 1.32** | **1.75 ± 1.23** | – |
| | Kasa+MAD | 6.05 ± 0.69 | 4.86 ± 0.56 | 0/20 |
| 小球冠 45° + 15% 离群 | RANSAC | **4.61 ± 2.76** | **3.78 ± 2.62** | – |
| | Kasa+MAD | 9.63 ± 1.44 | 7.45 ± 0.97 | 0/20 |

解读：完整半球且干净时 Kasa 反而更准（RANSAC 无噪声平均，见 §1.2）；
帽越小 Kasa 的代数偏差越主导（45° 时半径误差 ≈ RANSAC 的 2.8 倍，
注意 Kasa 误差 std 很小——是**系统性偏差**不是随机抖动）；
有离群时 RANSAC 全面碾压。这正是"单侧球冠上不稳"的定量复现与解法。
性能：1000 迭代、600 点约 **35ms/次**（纯 Python 循环，numpy 2.5.1）——
若采样数降到 1–2（法线采样）迭代数可降一个量级，实时性无问题。

### 4.2 圆柱/圆冒烟测试

- **Eberly 圆柱**（r=35mm 沿 z 轴，120° 可见弧，σ=1.5mm，800 点，10 次）：
  轴向误差 **0.24 ± 0.12°**；半径误差 **1.86 ± 0.30 mm**（偏差主导，见 §2.2，
  需几何重估半径）。
- **circle-fit 2D 圆**（r=35mm，120° 弧，σ=1.5mm，200 点，10 次，
  单位 mm）：taubinSVD 0.54±0.55，prattSVD 0.53±0.54，hyperLSQ 0.54±0.55，
  lm(几何) 0.55±0.55 —— 四种方法在该噪声水平下精度相当，Taubin 闭式解已够用。

---

## 5. 推荐结论

### 球拟合升级：自写"点+法线 RANSAC（固定/夹紧半径）+ 内点几何 LM 抛光"

- **骨架借 pyRANSAC-3D 的 `Sphere` 循环**（Apache-2.0，可合法 vendor 改写），
  但做两处手术：① 最小采样从 4 点改为 **1 点+法线**（桃半径用先验固定值，
  或 2 点+法线 + 半径夹紧 [25, 45]mm）；② 最优假设的内点集上跑 **几何正交距离
  LM 抛光**（照 circle-fit `lm()` 的结构，scipy `least_squares` 亦可，~20 行），
  半径固定时只估 3 参数。
- **Kasa 降级为快速初始化/ sanity check**，不再作为最终估计。
- 依据：实测 45° 球冠 RANSAC 已比 Kasa 准 2.8 倍（§4.1）；理论上 Kasa 小帽
  代数偏差 O(σ²) 且条件数 ~O(α⁻⁴)（§1.1）；法线把采样约束从球壳升级为射线、
  迭代数从 72 降到 7（§1.2）；固定半径删掉 Fisher 信息矩阵里最病态的方向（§1.3）。
- 不选方案：直接 `pip install pyransac3d` 当黑盒用——它的 Sphere 无法线、
  无固定半径，仍要改源码，vendor 改写比引入依赖更贴合"避免重依赖"铁律。

### 圆柱拟合：自写 PCL 风格"2 点+2 法线"RANSAC + Eberly 抛光轴向

- **最小采样/假设生成**：照 CloudCompare issue #1237 / PCL 的公开方法
  clean-room 自写（~40 行 numpy）：`a = n₁×n₂` 归一化 → 投影到 ⊥a 平面 →
  2×2 解射线交点得圆心半径。**不要复制 cylinder-ransac 代码**（无 LICENSE，
  且其实现叉积未归一化、阈值硬编码 0.1，有 bug）。
- **半径夹紧 [25, 50]mm** 作为 model check（袋 Ø60–85mm + 余量），
  离群阈值取 3–4mm。
- **抛光**：内点集上跑 cylinder_fitting 的 Eberly（BSD-3，vendor `fitting.py`
  单文件 114 行）精化轴向（实测 0.24°）；**半径另用几何均值 `mean(d_i)` 或
  几步 LM 重估**，修正 Eberly 代数残差的系统性半径偏差（实测约 1.9mm @ σ=1.5mm）。
- 不选方案：pyRANSAC-3D `Cylinder`（作者自述真实数据效果差）；
  cylinder-ransac 的 9 点 quadric（不保证圆柱）；整体 USAC 框架（过度工程）。

### 顺手可用的备选件

- circle-fit（MIT）：若走"投影到 ⊥轴平面拟合 2D 圆"的圆柱方案，或日后需要
  2D 截面圆，`taubinSVD` 一行调用即可，已实测（§4.2）。
- 所有推荐方案输入均为实测深度点（+深度派生法线），不引入 PCL/Open3D，
  符合管线铁律。

---

## 6. 附：本次产生的文件与复现方式

- 克隆：`references/github/{pyRANSAC-3D, circle-fit, cylinder_fitting, cylinder-ransac}`
  （`--depth 1`，全部成功）。
- 实验脚本（临时，不入库）：`/tmp/test_sphere_fit.py`、`/tmp/test_cylinder_circle.py`；
  PyPI 验证件：`/tmp/pipdl/pyransac3d-0.6.0-py3-none-any.whl`。
- 复现：`venv/bin/python /tmp/test_sphere_fit.py`（无需安装任何包）。
- 未改动任何项目代码文件。
