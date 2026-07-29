#!/usr/bin/env python3
"""
PeachPose 桃姿 Inspector — PySide6 数据集浏览与单路线验证 GUI。

职责: 离线加载 RGB-D 数据集，串联 YOLO → MobileSAM → 收敛安全管线
(SAM∩膨胀深度，仅实测深度几何)，叠加 2D 标注并驱动 Open3D 窗口，
用于算法验收。

在管线中的位置:
  支撑/GUI — 调用 ``InferenceEngine`` 与 ``CandidateEstimator``，不替代在线部署路径。

核心理论要点:
  - ``BagObservation`` 封装单帧输入；``CandidateEstimator.estimate_modes`` 返回
    收敛模式 (hybrid_dilated) 的 TargetPoseResult
  - 质量门控: 仅 status==ACCEPT 的 g3d 写入 PeachResult.grasp_ref_3d

主要类/入口:
  PeachInspector — QMainWindow 主窗口
  main() — ``python3 -m peach_pose.inspector.main_window``

快捷键:
  ← → 翻图 | Space 下一张 | R 刷新 | M SAM 开关
"""
import json
import sys
from pathlib import Path

# ── 自引导: 支持 python path/to/file.py 直接执行 ──
# 脚本模式下 Python 不设置 __package__, 相对导入 (from .config import ...)
# 会因 "attempted relative import with no known parent package" 而失败。
# 在相对导入执行之前注入项目根目录 + 设置 __package__, 使 "." 和 ".." 能正确解析。
if __name__ == "__main__" and __package__ is None:
    _PROJECT_ROOT = Path(__file__).resolve().parent.parent.parent
    sys.path.insert(0, str(_PROJECT_ROOT))
    __package__ = "peach_pose.inspector"

import cv2, numpy as np, time
from typing import List

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QScrollArea, QFrame, QSplitter, QGridLayout,
    QFileDialog,
)
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QPixmap, QAction, QKeySequence

from .config import *
from .models import PeachResult
from .sphere_ref import fit_sphere_reference
from ..fitting import estimate_normals
from ..visualization import O3DWindow, update_3d_windows
from ..contracts import BagObservation
from ..inference import InferenceEngine
from ..candidates import CandidateEstimator, MODE_IDS, MODE_LABELS
from ..validation import load_annotations


class PeachInspector(QMainWindow):
    """桃子检测浏览器 — 单路线 (SAM∩膨胀深度) 验证与 3D 可视化。

    每帧流程: 读图 → YOLO → (可选) SAM → CandidateEstimator 安全管线
    → 刷新 2D 标签/卡片/三窗格 Open3D。
    """

    def __init__(self, dataset_dir=DATASET_DIR, annotations_path=None):
        super().__init__()
        self.setWindowTitle("PeachPose 桃姿 — RGB-D 视觉验证台")
        self.resize(1640, 960)
        self.dataset_dir = dataset_dir
        self._annotations = load_annotations(annotations_path)

        self.image_ids = sorted([f.stem for f in (dataset_dir / "rgb").glob("*.png")])
        self.idx = 0
        self._results: List[PeachResult] = []
        self._sel: PeachResult = None
        self._sel_idx = -1
        self._safe_mode = MODE_IDS[0]
        self._candidate_estimator = CandidateEstimator()
        self._safe_results: dict = {}
        self._safe_target_idx = -1

        self._engine = InferenceEngine(
            yolo_model=str(YOLO_MODEL),
            sam_model=str(Path(__file__).resolve().parent.parent.parent / "model" / "mobile_sam.pt"),
            sam_max_bboxes=32,  # 繁忙帧 20+ 目标也需全掩膜，默认 8 会截断导致"有的看不见"
        )
        self._o3d = {}
        self._sam_masks = []       # SAM 分割结果 [(mask, bbox), ...]
        self._show_sam = True       # 是否显示 SAM 分割

        self._build_ui()
        self._bind_keys()
        if self.image_ids:
            # singleShot: 窗口 show 后再 goto(0)，避免布局未完成时渲染
            QTimer.singleShot(100, lambda: self.goto(0))
        self.statusBar().showMessage(
            f"{len(self.image_ids)} 张 | ← → 翻图 | M-SAM开关 | R 刷新")

    # ═══════════════════════════════════════════════════════════
    # 导航
    # ═══════════════════════════════════════════════════════════

    def _log(self, msg):
        """统一日志: 带时间戳输出到stderr, GUI也可重定向。"""
        t = time.time() - self._t0 if hasattr(self, '_t0') else 0
        print(f"[{t:.2f}s] {msg}", flush=True)

    def goto(self, idx: int):
        """加载第 idx 帧并跑完整感知管线 (检测 + 可选 SAM + 安全管线)。"""
        if idx < 0 or idx >= len(self.image_ids): return
        self.idx = idx; img_id = self.image_ids[idx]
        self._t0 = time.time()
        self._log(f"=== 加载 {img_id} [#{idx+1}/{len(self.image_ids)}] ===")

        self._rgb = cv2.imread(str(self.dataset_dir / "rgb" / f"{img_id}.png"))
        self._depth = cv2.imread(str(self.dataset_dir / "depth" / f"{img_id}.png"),
                                 cv2.IMREAD_UNCHANGED)
        if self._rgb is None:
            self._log(f"✗ RGB读取失败")
            self.statusBar().showMessage(f"✗ 无法加载 {img_id}")
            return
        if self._depth is None:
            self._depth = np.zeros(self._rgb.shape[:2], dtype=np.uint16)
        self._log(f"   RGB={self._rgb.shape[1]}x{self._rgb.shape[0]}  "
                  f"Depth={'OK' if self._depth.max() > 0 else 'ZERO'}")

        # ── ① YOLO 检测 ──
        dets = self._engine.detect(self._rgb)
        self._detections = dets
        self._log(f"   YOLO: {len(dets)} detections")

        # 深度有效像素: 0 与 65535 视为无效 (Kinect 常见 sentinels)
        valid_depth = ((self._depth > 0) & (self._depth < 65535)).sum()
        self._log(f"   深度: {valid_depth}有效像素 (无效={self._depth.size-valid_depth})")

        # ── ② SAM 分割 (mask 供安全管线与 2D 叠加) ──
        self._sam_masks = []
        if self._show_sam and dets:
            self._sam_masks = self._engine.segment_detections(self._rgb, dets)
            self._log(f"   SAM: {len(self._sam_masks)} masks")

        # ── 逐检测建立结果容器 + 球体拟合 (仅可视化参考) ──
        self._results = []
        n_sphere = 0
        for det in dets:
            r = PeachResult(bbox=det["bbox"])
            r.class_name = det["class_name"]; r.class_id = det["class_id"]
            pts, nrms = self._extract_foreground_points(det["bbox"])
            if len(pts) >= 30:
                c, rad = fit_sphere_reference(pts, nrms)
                if c is not None:
                    r.center_3d = c
                    r.radius_m = rad
                    n_sphere += 1
            self._results.append(r)
        if dets:
            self._log(f"   球体参考: {n_sphere}/{len(dets)} 拟合成功")

        # ── ③ 收敛安全管线: SAM∩膨胀深度 → 实测深度几何 → 三态门控 ──
        self._evaluate_safe_modes(dets)

        sam_info = f"  |  SAM: {len(self._sam_masks)} masks" if self._sam_masks else ""
        depth_tag = "Depth:OK" if self._depth.max() > 0 else "Depth:NONE(2D)"
        n_ok = sum(1 for r in self._results if r.success)

        self.lbl_info.setText(f"[{idx+1}/{len(self.image_ids)}] {img_id}"
                              f"  |  {len(self._results)}桃  {n_ok}成功"
                              f"  |  {time.time()-self._t0:.1f}s"
                              f"  |  安全前景: {MODE_LABELS[self._safe_mode]}"
                              f"  |  {depth_tag}"
                              f"  |  GT: {len(self._annotations.get(img_id, []))}"
                              f"{sam_info}")

        # 每帧默认选中安全管线目标，否则第一个检测
        self._sel = None; self._sel_idx = -1
        if 0 <= self._safe_target_idx < len(self._results):
            self._sel_idx = self._safe_target_idx
            self._sel = self._results[self._safe_target_idx]
        elif self._results:
            self._sel = self._results[0]; self._sel_idx = 0

        self._render_rgb()
        self._render_depth()
        self._build_cards()

        for title in ("ROI点云(扩大)", "ROI滤波+拟合"):
            if title not in self._o3d:
                self._o3d[title] = O3DWindow(title)
        self._update_3d()

    def _evaluate_safe_modes(self, dets, requested_index=None):
        """Run the converged foreground route through the safety pipeline."""
        self._safe_results = {}
        self._safe_target_idx = -1
        candidates = [(i, d) for i, d in enumerate(dets)
                      if d.get("class_id") in (0, 1) and d.get("conf", 0.0) >= 0.5]
        if not candidates:
            self.lbl_safe.setText(
                "当前决策：REOBSERVE　未检测到置信度 ≥ 0.5 的可评估目标")
            self.lbl_safe.setStyleSheet(self._decision_style("REOBSERVE"))
            for r in self._results:
                r.grasp_ref_3d = None
                r.success = False
            return

        chosen = next(((i, d) for i, d in candidates if i == requested_index), None)
        target_idx, det = chosen or candidates[0]
        self._safe_target_idx = target_idx
        bbox = tuple(det["bbox"])
        sam_mask = next((mask for mask, box in self._sam_masks
                         if tuple(box) == bbox), None)
        obs = BagObservation(
            rgb=self._rgb, depth=self._depth, camera_K=K_AZURE,
            detections=[det], frame_id="camera_depth_optical_frame",
            metadata={"model_version": MODEL_VERSION,
                      "calibration_version": CALIBRATION_VERSION})

        self._safe_results = self._candidate_estimator.estimate_modes(
            obs, f"{self.image_ids[self.idx]}:{target_idx}", bbox, sam_mask)

        self._apply_safe_mode()
        self._update_safe_label()
        for mode, result in self._safe_results.items():
            pose = result.grasp_3d
            diameter = result.metrics.get("bag_diameter_upper_m")
            d_text = f"{diameter*1000:.0f}mm" if diameter is not None else "?"
            diag = pose.diagnostic_info
            self._log(f"   SAFE/{result.target_kind}/{mode}: {pose.status} D={d_text} "
                      f"travel={pose.suggested_travel_m*100:.1f}cm "
                      f"axis={diag.get('axis_source','?')}"
                      f"(conf={diag.get('axis_confidence',0):.2f},"
                      f"θ_err={diag.get('theta_err_deg',0):.1f}°) "
                      f"flags={pose.diagnostic_flags}")

    def _apply_safe_mode(self):
        """Expose only an ACCEPT result to 3D robot-pose visualization."""
        for r in self._results:
            r.grasp_ref_3d = None
            r.success = False
        result = self._safe_results.get(self._safe_mode)
        if (result is not None and result.grasp_3d.status == "ACCEPT"
                and 0 <= self._safe_target_idx < len(self._results)):
            target = self._results[self._safe_target_idx]
            target.grasp_ref_3d = result.grasp_3d
            target.success = True

    def _update_safe_label(self):
        colors = {"ACCEPT": "#1a7f37", "REOBSERVE": "#bf8700", "REJECT": "#cf222e"}
        selected_result = self._safe_results.get(self._safe_mode)
        if selected_result is None:
            self.lbl_safe.setText(
                f"当前决策：REOBSERVE　{MODE_LABELS[self._safe_mode]} 无可用实测掩膜")
            self.lbl_safe.setStyleSheet(self._decision_style("REOBSERVE"))
        else:
            pose = selected_result.grasp_3d
            diameter = selected_result.metrics.get("bag_diameter_upper_m")
            travel = selected_result.metrics.get("travel_m")
            timing = self._candidate_estimator.last_timings_ms.get(self._safe_mode)
            details = []
            if diameter is not None:
                details.append(f"袋径上界 {diameter*1000:.0f} mm")
            if travel is not None:
                details.append(f"建议行程 {travel*100:.1f} cm")
            if timing is not None:
                details.append(f"计算 {timing:.1f} ms")
            flags = pose.diagnostic_flags or []
            reason = f"　诊断：{', '.join(flags)}" if flags else ""
            self.lbl_safe.setText(
                f"当前决策：{pose.status}　{MODE_LABELS[self._safe_mode]}"
                f"　目标 #{self._safe_target_idx+1}　{'　'.join(details)}{reason}")
            self.lbl_safe.setStyleSheet(self._decision_style(pose.status))

    @staticmethod
    def _decision_style(status):
        palette = {
            "ACCEPT": ("#dafbe1", "#1a7f37"),
            "REOBSERVE": ("#fff8c5", "#9a6700"),
            "REJECT": ("#ffebe9", "#cf222e"),
        }
        background, foreground = palette.get(status, ("#f6f8fa", "#24292f"))
        return (f"background:{background};color:{foreground};"
                f"border:1px solid {foreground};border-radius:7px;"
                "padding:9px 12px;font-weight:bold;font-size:14px;")

    def next(self): self.goto(min(self.idx + 1, len(self.image_ids) - 1))
    def prev(self): self.goto(max(self.idx - 1, 0))

    # ═══════════════════════════════════════════════════════════
    # UI 构建
    # ═══════════════════════════════════════════════════════════

    def _build_ui(self):
        c = QWidget(); self.setCentralWidget(c)
        root = QVBoxLayout(c); root.setContentsMargins(6, 6, 6, 6); root.setSpacing(4)

        # 顶栏
        top = QHBoxLayout()
        self.lbl_info = QLabel("加载中...")
        self.lbl_info.setStyleSheet("font-weight:bold; font-size:14px; color:#24292f;")
        top.addWidget(self.lbl_info); top.addStretch()

        export_button = QPushButton("导出当前诊断")
        export_button.clicked.connect(self._export_current)
        top.addWidget(export_button)
        root.addLayout(top)

        self.lbl_safe = QLabel("安全管线加载中...")
        self.lbl_safe.setWordWrap(True)
        self.lbl_safe.setStyleSheet(
            "background:#f6f8fa;color:#24292f;border:1px solid #d0d7de;"
            "border-radius:5px;padding:5px;font-weight:bold;")
        root.addWidget(self.lbl_safe)

        splitter = QSplitter(Qt.Horizontal)

        # 左: RGB + 深度
        left = QWidget(); ll = QVBoxLayout(left); ll.setContentsMargins(0, 0, 0, 0)
        for name, minsize in [("lbl_rgb", (700, 500)), ("lbl_depth", (700, 180))]:
            lbl = QLabel(); lbl.setAlignment(Qt.AlignCenter)
            lbl.setMinimumSize(*minsize); lbl.setStyleSheet("background:#1a1a2e;")
            setattr(self, name, lbl); ll.addWidget(lbl)
        splitter.addWidget(left)

        # 中: 卡片
        mid = QWidget(); ml = QVBoxLayout(mid); ml.setContentsMargins(0, 0, 0, 0)
        ml.addWidget(QLabel("<b>📋 检测结果</b>"))
        self.scroll_cards = QScrollArea(); self.scroll_cards.setWidgetResizable(True)
        self.cards_widget = QWidget()
        self.cards_layout = QVBoxLayout(self.cards_widget)
        self.cards_layout.setSpacing(4); self.cards_layout.addStretch()
        self.scroll_cards.setWidget(self.cards_widget)
        self.scroll_cards.setMinimumWidth(300); self.scroll_cards.setMaximumWidth(380)
        ml.addWidget(self.scroll_cards); splitter.addWidget(mid)

        # 右: 说明（精简后仅保留提示）
        right = QWidget(); rl = QVBoxLayout(right); rl.setContentsMargins(0, 0, 0, 0)
        hint = QLabel("🧪 安全管线：SAM∩膨胀深度（袋=圆柱定轴 / 果=球+梗洼）\n"
                      "绿 ACCEPT / 黄 REOBSERVE / 红 REJECT　仅 ACCEPT 进入抓取参考输出\n"
                      "3D：绿线框=球体参考，橙线框=圆柱工具，金环=入口起点(TCP)")
        hint.setStyleSheet("color:#656d76; font-size:11px; padding:3px;")
        hint.setWordWrap(True)
        rl.addWidget(hint)
        rl.addStretch()
        splitter.addWidget(right)
        splitter.setSizes([860, 380, 100])
        root.addWidget(splitter, stretch=1)

        # 底栏
        nav = QHBoxLayout()
        for text, slot in [("◀ 上一张", self.prev), ("下一张 ▶", self.next)]:
            btn = QPushButton(text); btn.clicked.connect(slot); nav.addWidget(btn)
        nav.addStretch()
        self.lbl_summary = QLabel(""); nav.addWidget(self.lbl_summary)
        root.addLayout(nav)

    # ═══════════════════════════════════════════════════════════
    # 渲染
    # ═══════════════════════════════════════════════════════════

    def _render_rgb(self):
        """RGB + SAM分割遮罩 + 检测框。"""
        vis = self._rgb.copy()

        # 冻结集人工真值：洋红框/轮廓、袋底圆点、袋颈三角。
        for ann in self._annotations.get(self.image_ids[self.idx], []):
            x1, y1, x2, y2 = map(int, ann["bbox"])
            cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 0, 255), 2)
            for flat in ann.get("segmentation", []):
                pts = np.asarray(flat, dtype=float).reshape(-1, 2).round().astype(np.int32)
                if len(pts) >= 3:
                    cv2.polylines(vis, [pts], True, (255, 0, 255), 2)
            if ann.get("bottom_px"):
                cv2.circle(vis, tuple(map(int, ann["bottom_px"])), 6, (255, 0, 255), -1)
            if ann.get("neck_px"):
                u, v = map(int, ann["neck_px"])
                triangle = np.array([[u, v-7], [u-6, v+5], [u+6, v+5]], np.int32)
                cv2.fillPoly(vis, [triangle], (255, 0, 255))

        # ── SAM 分割遮罩叠加 (半透明彩色) ──
        SAM_COLORS = [
            (255, 100, 50), (50, 200, 255), (50, 255, 100), (255, 200, 50),
            (200, 50, 255), (100, 255, 200), (255, 150, 100), (150, 100, 255),
        ]
        for i, (mask, bbox) in enumerate(self._sam_masks):
            color = SAM_COLORS[i % len(SAM_COLORS)]
            # 半透明遮罩
            overlay = vis.copy()
            overlay[mask] = color
            vis = cv2.addWeighted(overlay, 0.30, vis, 0.70, 0)
            # 遮罩轮廓
            contours, _ = cv2.findContours(
                mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(vis, contours, -1, color, 2)

        # 当前安全方案的实际入模前景与位姿，白色轮廓区别于原始 SAM 彩色轮廓。
        safe_result = self._safe_results.get(self._safe_mode)
        if safe_result is not None and self._safe_target_idx >= 0:
            x1, y1, x2, y2 = self._results[self._safe_target_idx].bbox
            x1, y1 = max(0, x1), max(0, y1)
            x2, y2 = min(vis.shape[1], x2), min(vis.shape[0], y2)
            local = safe_result.grasp_2d.foreground_mask
            if local is not None and local.shape == (y2-y1, x2-x1):
                full = np.zeros(vis.shape[:2], dtype=np.uint8)
                full[y1:y2, x1:x2] = local.astype(np.uint8)
                contours, _ = cv2.findContours(
                    full, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(vis, contours, -1, (255, 255, 255), 3)
            g2d = safe_result.grasp_2d
            if g2d.bag_axis_line and all(p is not None for p in g2d.bag_axis_line):
                a, b = g2d.bag_axis_line
                cv2.arrowedLine(vis, tuple(map(int, a)), tuple(map(int, b)),
                                (255, 255, 0), 3, tipLength=0.12)
            status = safe_result.grasp_3d.status
            color = {"ACCEPT": (0, 220, 0), "REOBSERVE": (0, 180, 255),
                     "REJECT": (0, 60, 255)}[status]
            cv2.putText(vis, f"SAFE/{self._safe_mode}: {status}",
                        (x1, min(vis.shape[0]-8, y2+18)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)

        for i, r in enumerate(self._results):
            x1, y1, x2, y2 = r.bbox
            col = CLASS_COLORS.get(r.class_id, (200, 200, 200))
            sel = (i == self._sel_idx)

            # bbox
            cv2.rectangle(vis, (x1 - (2 if sel else 0), y1 - (2 if sel else 0)),
                          (x2 + (2 if sel else 0), y2 + (2 if sel else 0)),
                          (0, 255, 255) if sel else col, 4 if sel else 2)
            # 标签
            cv2.putText(vis, f"{'★ ' if sel else ''}#{i+1} {r.class_name}",
                        (x1, max(y1 - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, col, 1)

        self._cv2qt(vis, self.lbl_rgb)

    def _render_depth(self):
        """深度图渲染。

        PCD等RGB-only数据集: 深度图面板显示 SAM 分割遮罩 (半透明),
        底部署名标注无深度状态。
        """
        if self._depth is None or self._depth.max() == 0:
            # ── 无深度数据: 深灰底 + SAM半透明遮罩 + bbox ──
            vis = np.zeros((self._rgb.shape[0], self._rgb.shape[1], 3), dtype=np.uint8)
            vis[:] = (50, 50, 50)

            # 底部署名条
            banner_h = 30
            vis[-banner_h:, :] = (40, 40, 80)
            cv2.putText(vis, "PCD / RGB-Only  (无深度数据)", (10, vis.shape[0] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 180, 220), 1, cv2.LINE_AA)

            # SAM 半透明遮罩 (与 _render_rgb 一致的 alpha 混合)
            SAM_COLORS = [
                (255, 100, 50), (50, 200, 255), (50, 255, 100), (255, 200, 50),
                (200, 50, 255), (100, 255, 200), (255, 150, 100), (150, 100, 255),
            ]
            for i, (mask, bbox) in enumerate(self._sam_masks):
                color = SAM_COLORS[i % len(SAM_COLORS)]
                overlay = vis.copy()
                overlay[mask] = color
                vis = cv2.addWeighted(overlay, 0.35, vis, 0.65, 0)
                # 遮罩轮廓
                contours, _ = cv2.findContours(
                    mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(vis, contours, -1, color, 2)
        else:
            d = np.clip(self._depth.astype(np.float32) / 3000 * 255, 0, 255).astype(np.uint8)
            vis = cv2.applyColorMap(d, cv2.COLORMAP_JET)

            # 深度标签
            cv2.putText(vis, f"Depth: {self._depth.shape[1]}x{self._depth.shape[0]} RAW", (8, 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

        # ── 叠加检测框 (两个分支共用) ──
        for i, r in enumerate(self._results):
            x1, y1, x2, y2 = r.bbox
            sel = (i == self._sel_idx)
            cv2.rectangle(vis, (x1, y1), (x2, y2),
                          (0, 255, 255) if sel else (255, 255, 255),
                          4 if sel else 1)
            # 标签
            label = f"{'★' if sel else ''}{r.class_name}"
            cv2.putText(vis, label, (x1, max(y1 - 4, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                        (0, 255, 255) if sel else (200, 200, 200), 1)
        self._cv2qt(vis, self.lbl_depth)

    def _cv2qt(self, img, label):
        """OpenCV BGR/灰度 → QPixmap，按 QLabel 可用区域等比缩放（不裁剪）。"""
        # QImage 引用 numpy 缓冲区，需在 resize 后仍保持 img 存活 (局部变量即可)
        h, w = img.shape[:2]
        if label.width() > 50 and label.height() > 50:
            s = min(label.width() / w, label.height() / h, 1)
            img = cv2.resize(img, (int(w * s), int(h * s)))
        if img.ndim == 2:
            q = QImage(img.data, img.shape[1], img.shape[0], img.shape[1],
                       QImage.Format_Grayscale8)
        else:
            rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            q = QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.shape[1] * 3,
                       QImage.Format_RGB888)
        label.setPixmap(QPixmap.fromImage(q))

    # ═══════════════════════════════════════════════════════════
    # 卡片 + 图例
    # ═══════════════════════════════════════════════════════════

    def _build_cards(self):
        while self.cards_layout.count() > 1:
            it = self.cards_layout.takeAt(0)
            if it.widget(): it.widget().deleteLater()
        for i, r in enumerate(self._results):
            self.cards_layout.insertWidget(self.cards_layout.count() - 1, self._card(i, r))
        n = len(self._results); ok = sum(1 for r in self._results if r.success)
        safe = self._safe_results.get(self._safe_mode)
        safe_text = safe.grasp_3d.status if safe is not None else "N/A"
        self.lbl_summary.setText(f"视觉参考 {ok}/{n} | 当前安全状态 {safe_text}")

    def _card(self, i, r):
        sel = (i == self._sel_idx)
        f = QFrame(); f.setFrameStyle(QFrame.StyledPanel)
        f.setStyleSheet(
            f"QFrame{{background:{'#e0f7fa' if sel else '#fff'};"
            f"border:{'2px solid #00bcd4' if sel else '1px solid #d0d7de'};"
            "border-radius:6px;padding:6px;margin:2px;}")
        f.setCursor(Qt.PointingHandCursor)
        lo = QGridLayout(f); lo.setVerticalSpacing(2); lo.setHorizontalSpacing(6)
        col = CLASS_COLORS.get(r.class_id, (200, 200, 200))
        ch = f"#{col[2]:02x}{col[1]:02x}{col[0]:02x}"
        lo.addWidget(QLabel(f"<b style='color:{ch};'>#{i+1}</b> {r.class_name}"), 0, 0)
        st = "✓" if r.success else (f"✗ {r.error}" if r.error else "—")
        lo.addWidget(QLabel(f"<span style='color:{'green' if r.success else '#656d76'};'>{st}</span>"),
                     0, 1, Qt.AlignRight)
        row = 1
        if i == self._safe_target_idx:
            safe = self._safe_results.get(self._safe_mode)
            if safe is not None:
                status = safe.grasp_3d.status
                color = {"ACCEPT": "#1a7f37", "REOBSERVE": "#bf8700",
                         "REJECT": "#cf222e"}[status]
                diameter = safe.metrics.get("bag_diameter_upper_m")
                detail = f" D={diameter*1000:.0f}mm" if diameter is not None else ""
                lo.addWidget(QLabel(
                    f"安全/{MODE_LABELS[self._safe_mode]}: "
                    f"<b style='color:{color}'>{status}</b>{detail}"), 1, 0, 1, 2)
                row = 2
        if r.center_3d is not None:
            lo.addWidget(QLabel(f"球体 R={r.radius_m*1000:.0f}mm (参考)"), row, 0, 1, 2)
        f.mousePressEvent = lambda e, r=r, idx=i: self._select(r, idx)
        return f

    def _select(self, r, idx=-1):
        self._sel = r; self._sel_idx = idx
        if (0 <= idx < len(getattr(self, "_detections", []))
                and self._detections[idx].get("class_id") in (0, 1)):
            self._evaluate_safe_modes(self._detections, idx)
            self._apply_safe_mode()
        self._log(f"   选中 #{idx+1} {r.class_name} success={r.success}"
                  f" grasp={'OK' if r.grasp_ref_3d else 'None'}")
        self._render_rgb(); self._render_depth(); self._build_cards(); self._update_3d()

    # ═══════════════════════════════════════════════════════════
    # 3D
    # ═══════════════════════════════════════════════════════════

    def _update_3d(self):
        """委托 visualization.update_3d_windows 刷新三窗格 (有球体参考或抓取参考即更新)。"""
        has_sphere = self._sel is not None and self._sel.center_3d is not None
        has_g3d = (self._sel is not None and self._sel.grasp_ref_3d is not None
                   and self._sel.grasp_ref_3d.entry_start is not None)
        if not (has_sphere or has_g3d):
            self._log(f"   3D跳过: 无球体参考且无 ACCEPT 抓取参考")
            return
        sphere_info = f" R={self._sel.radius_m*1000:.0f}mm" if has_sphere else ""
        grasp_info = (f" travel={self._sel.grasp_ref_3d.suggested_travel_m*100:.0f}cm"
                      f" D={self._sel.grasp_ref_3d.bag_diameter_upper_m*1000:.0f}mm"
                      if has_g3d else "")
        self._log(f"   3D更新:{sphere_info}{grasp_info}")
        update_3d_windows(self._o3d, self._sel, self.dataset_dir,
                          self.image_ids[self.idx], K=K_AZURE)

    def _export_current(self):
        default = self.dataset_dir / f"diagnostic_{self.image_ids[self.idx]}.json"
        path, _ = QFileDialog.getSaveFileName(
            self, "导出当前诊断", str(default), "JSON (*.json)")
        if not path:
            return
        modes = {}
        for mode, result in self._safe_results.items():
            modes[mode] = {
                "label": MODE_LABELS[mode], "metrics": result.metrics,
                "pose": result.grasp_3d.to_dict(),
                "mask_source": result.mask_source,
            }
        payload = {
            "frame_id": self.image_ids[self.idx],
            "selected_detection": self._safe_target_idx,
            "selected_mode": self._safe_mode,
            "annotations": self._annotations.get(self.image_ids[self.idx], []),
            "modes": modes,
        }
        Path(path).write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        self.statusBar().showMessage(f"已导出 {path}", 4000)

    # ═══════════════════════════════════════════════════════════
    # 快捷键 + 关闭
    # ═══════════════════════════════════════════════════════════

    def closeEvent(self, e):
        for v in self._o3d.values(): v.close()
        super().closeEvent(e)

    def _bind_keys(self):
        """QAction + QKeySequence: WidgetWithChildrenShortcut 使子控件聚焦时快捷键仍生效。"""
        for key, slot in [(Qt.Key_Left, self.prev), (Qt.Key_Right, self.next),
                           (Qt.Key_Space, self.next)]:
            a = QAction("nav", self, triggered=slot, shortcut=QKeySequence(key))
            a.setShortcutContext(Qt.WidgetWithChildrenShortcut)
            self.addAction(a)
        a = QAction("refresh", self, triggered=lambda: self.goto(self.idx),
                shortcut=QKeySequence("R"))
        a.setShortcutContext(Qt.WidgetWithChildrenShortcut)
        self.addAction(a)
        # SAM 显示切换: M
        a = QAction("toggle_sam", self, triggered=lambda: self._toggle_sam(),
                    shortcut=QKeySequence("M"))
        a.setShortcutContext(Qt.WidgetWithChildrenShortcut)
        self.addAction(a)

    def _extract_foreground_points(self, bbox):
        """bbox 内实测深度前景 → 相机系点云+法线 (仅供球体参考拟合)。

        深度带: bbox 中心 40% 区域中值 ± 4×MAD；再与 IoU>0.3 的 SAM mask 取交。
        只用传感器实测深度，返回 ((N,3) 米制点云, (N,3) 法线)；不足 10 点返回空。
        """
        x1, y1, x2, y2 = bbox
        m = 5
        x1e, y1e = max(0, x1 - m), max(0, y1 - m)
        x2e, y2e = min(self._depth.shape[1], x2 + m), min(self._depth.shape[0], y2 + m)
        roi = self._depth[y1e:y2e, x1e:x2e]
        valid = (roi > 0) & (roi < 65535)
        if valid.sum() < 10:
            return np.empty((0, 3)), np.empty((0, 3))

        h, w = roi.shape
        ch, cw = int(h * 0.4), int(w * 0.4)
        cy0, cx0 = h // 2, w // 2
        patch = roi[cy0 - ch//2:cy0 + ch//2, cx0 - cw//2:cx0 + cw//2]
        center_valid = patch[(patch > 0) & (patch < 65535)]
        if len(center_valid) < 10:
            return np.empty((0, 3)), np.empty((0, 3))
        d_med = np.median(center_valid)
        band = max(np.median(np.abs(center_valid.astype(float) - d_med)), 50)
        fg = valid & (np.abs(roi.astype(float) - d_med) < band * 4)

        # SAM mask 增强 (IoU 匹配)
        best_iou, best_mask = 0.0, None
        for mask, mbox in self._sam_masks:
            mx1, my1, mx2, my2 = mbox
            ix1, iy1 = max(x1, mx1), max(y1, my1)
            ix2, iy2 = min(x2, mx2), min(y2, my2)
            if ix1 < ix2 and iy1 < iy2:
                inter = (ix2 - ix1) * (iy2 - iy1)
                union = (x2-x1)*(y2-y1) + (mx2-mx1)*(my2-my1) - inter
                iou = inter / max(union, 1)
                if iou > best_iou:
                    best_iou, best_mask = iou, mask
        if best_mask is not None and best_iou > 0.3:
            mroi = best_mask[y1e:y2e, x1e:x2e]
            if mroi.shape == roi.shape:
                fg = fg & mroi

        ys, xs = np.where(fg)
        z = roi[ys, xs].astype(np.float64) / 1000.0  # mm → m
        ok = (z > 0.3) & (z < 3.0)
        ys, xs, z = ys[ok], xs[ok], z[ok]
        if len(z) < 10:
            return np.empty((0, 3)), np.empty((0, 3))
        X = (xs + x1e - K_AZURE["cx"]) * z / K_AZURE["fx"]
        Y = (ys + y1e - K_AZURE["cy"]) * z / K_AZURE["fy"]
        points = np.column_stack([X, Y, z])

        # 法线 (有序深度图邻域叉积, 朝向相机)
        nmap, nvalid = estimate_normals(roi, x1e, y1e, K_AZURE)
        nrms = nmap[ys, xs]
        ok_n = nvalid[ys, xs]
        return points[ok_n], nrms[ok_n]

    def _toggle_sam(self):
        self._show_sam = not self._show_sam
        self._engine.reset()  # 强制重建模型缓存
        self.statusBar().showMessage(f"SAM 分割: {'ON' if self._show_sam else 'OFF'}", 2000)
        self.goto(self.idx)


# ═══════════════════════════════════════════════════════════════
# 样式 & 入口
# ═══════════════════════════════════════════════════════════════

STYLE = """
*{font-family:'Segoe UI','Noto Sans CJK SC','Microsoft YaHei',sans-serif;font-size:12px;}
QMainWindow{background:#fff;} QWidget{background:#fff;color:#24292f;}
QPushButton{background:#f6f8fa;color:#24292f;border:1px solid #d0d7de;border-radius:6px;padding:6px 14px;}
QPushButton:hover{background:#0969da;color:#fff;}
QComboBox{background:#f6f8fa;color:#24292f;border:1px solid #d0d7de;border-radius:4px;padding:3px 8px;}
QScrollArea{border:none;} QStatusBar{background:#f6f8fa;color:#656d76;}
"""


def main():
    """CLI 入口: ``--dataset`` 指定 RGB/depth 目录根路径。"""
    import argparse
    p = argparse.ArgumentParser(description="PeachPose 桃姿 Inspector")
    p.add_argument("--dataset", type=str, default=str(DATASET_DIR))
    p.add_argument("--annotations", type=str, default=None)
    args = p.parse_args()
    app = QApplication(sys.argv); app.setStyle('Fusion'); app.setStyleSheet(STYLE)
    PeachInspector(Path(args.dataset), args.annotations).show(); sys.exit(app.exec())


if __name__ == "__main__": main()
