"""Inspector 全局配置 — 相机内参、数据集路径与可视化参数。

职责: 集中存放 GUI 与可视化共用的常量，避免 magic number 散落各处。

在管线中的位置:
  支撑/GUI — 不参与算法推理，为 pinhole 反投影、YOLO 类别色、3D 标记色
  提供单一配置源。

核心理论要点:
  - Azure Kinect pinhole 内参: fx/fy 由 FOV 推导，cx/cy 为光心 (通常 ≈ 图像中心)
  - 深度单位: 数据集 PNG 为 uint16 毫米；算法内部统一 /1000 → 米
  - ``TOOL_GEOMETRY`` 自 contracts 重导出，保证工具内径与管线输出一致

主要常量:
  K_AZURE, DATASET_DIR, YOLO_MODEL, KEYPOINT_COLORS, TOOL_GEOMETRY
"""
from pathlib import Path

# ── 相机内参 (Azure Kinect, 1280×720 RGB, FOV 90°×59°) ──
# pinhole: fx = (W/2) / tan(HFOV/2) = 640 / tan(45°) = 640
#          fy = (H/2) / tan(VFOV/2) = 360 / tan(29.5°) ≈ 636
# 反投影: X = (u - cx) * Z / fx,  Y = (v - cy) * Z / fy  (Z 单位: m)
K_AZURE = {"fx": 640.0, "fy": 636.0, "cx": 640.0, "cy": 360.0}

# ── 数据集路径 ──
DATASET_DIR = Path(__file__).resolve().parent.parent.parent / "data" / "dataset"
YOLO_MODEL = Path(__file__).resolve().parent.parent.parent / "model" / "best.pt"
MODEL_VERSION = (
    "yolo:6981750db67a726e|mobile_sam:6dbb90523a35330f")
CALIBRATION_VERSION = "azure-fov-derived-v0-not-robot-calibrated"

# ── 类别定义 (与 YOLO best.pt 训练标签一致) ──
CLASS_COLORS = {0: (0, 220, 0), 1: (255, 200, 0)}  # OpenCV BGR: bag=绿, nobag=橙

# ── 关键点可视化颜色 (2D BGR / 3D RGB 归一化 [0,1]) ──
KEYPOINT_COLORS = {
    "center":  {"label": "球心(参考)", "bgr": (0, 230, 0),   "rgb3d": (0.0, 0.9, 0.0)},
    "entry_start": {"label": "入口起点(TCP)", "bgr": (0, 255, 255), "rgb3d": (1.0, 1.0, 0.0)},
    "cylinder":    {"label": "圆柱包络",      "bgr": (100, 100, 255), "rgb3d": (0.5, 0.5, 0.5)},
}

# ── 工具几何 (从 contracts 导入, 单一数据源) ──
from ..contracts import TOOL_GEOMETRY  # noqa: F401  # 重新导出供 visualization / GUI 使用
