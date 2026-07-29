"""Inspector 数据模型 — 单帧单检测的聚合结果容器。

职责: 在 GUI 层桥接 YOLO 检测与收敛安全管线输出的 ``BagGraspReference3D``，
供卡片列表、2D 叠加与 ``update_3d_windows`` 统一读取。

在管线中的位置:
  支撑/GUI — 非 contracts 正式输出；是 Inspector 对一帧内每个 YOLO 检测的
  「展示用快照」，success 表示安全管线对该目标给出 ACCEPT。

核心理论要点:
  - 坐标系: 所有 3D 向量/点均在相机光学系，单位米
  - ``grasp_ref_3d``: 圆柱套入位姿，含 entry_start、translation_direction (Zg)、
    suggested_travel_m 与三态门控 status

主要类型:
  PeachResult — 单桃子检测结果 dataclass
"""
from dataclasses import dataclass
from typing import Optional, Tuple, Any
import numpy as np


@dataclass
class PeachResult:
    """单个桃子的完整处理结果 (相机光学坐标系, 单位米)。

    聚合 YOLO 类别、bbox 与安全管线 ``BagGraspReference3D``，
    供 Inspector 渲染与 3D 窗口更新；不改变 contracts 中的正式输出类型。

    Attributes:
        img_id: 数据集帧 ID (可选, 由 GUI 填充)
        class_id / class_name: YOLO 类别 (0=peach_bag, 1=peach_nobag)
        bbox: (x1, y1, x2, y2) 像素框
        center_3d / radius_m: 球体拟合 (仅可视化参考, 不参与安全判定)
        grasp_ref_3d: 安全管线 ``BagGraspReference3D`` (仅 ACCEPT 时写入)
        success: 安全管线是否给出 ACCEPT
        error: 异常信息
    """
    img_id: str = ""
    class_id: int = 0
    class_name: str = ""
    bbox: Tuple[int, int, int, int] = (0, 0, 0, 0)

    # 球体拟合 (仅可视化参考, 不参与安全判定)
    center_3d: Optional[np.ndarray] = None
    radius_m: float = 0.0

    # 安全管线结果 — 圆柱套入位姿 (contracts.BagGraspReference3D)
    grasp_ref_3d: Optional[Any] = None

    # 元信息
    success: bool = False
    error: str = ""
