"""Open3D 3D 可视化 — 独立窗口 + QTimer 非阻塞渲染。

职责: 将 RGB-D 与安全管线结果转为 Open3D 点云、线框与圆柱工具几何体，
供 Inspector 三窗格展示 (全场景 / ROI / 滤波+拟合)。

在管线中的位置:
  支撑/GUI — 位于几何拟合之后，仅用于人工验收与调试，不参与抓取决策。

核心理论要点:
  - pinhole RGBD 点云: depth_scale=1000 (mm→m), 内参 cx/cy 需减去 ROI 偏移
  - 抓取系可视化: 圆柱轴线 = translation_direction (Zg), 入口圆环 = entry_start (TCP)
  - Qt 事件循环与 Open3D 阻塞冲突: 用 QTimer 周期性 poll_events，避免卡死 GUI

主要 API:
  O3DWindow, make_rgbd_pointcloud, update_3d_windows
"""
import numpy as np, open3d as o3d, cv2
from scipy.spatial import cKDTree
from PySide6.QtCore import QTimer
from .depth import to_open3d_pointcloud
from .inspector.config import K_AZURE, KEYPOINT_COLORS, TOOL_GEOMETRY


def _safe_norm(v):
    """安全归一化: 零向量返回零向量，避免除零破坏后续叉积/旋转。"""
    v = np.asarray(v, dtype=float)
    n = np.linalg.norm(v)
    return v / n if n > 1e-10 else v


def _orthogonal_basis(v):
    """给定单位方向 v, 构造正交平面基 (u, w)，用于在任意轴上绘制入口/出口圆环。

    选 reference 轴与 v 不共线，两次 cross 得右手正交系。
    """
    v = _safe_norm(v)
    ref = np.array([1.0, 0.0, 0.0]) if abs(v[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = _safe_norm(np.cross(v, ref))
    w = _safe_norm(np.cross(v, u))
    return u, w


def _rotate_mesh_to_dir(mesh, target_dir, source_dir=(0, 1, 0)):
    """Rodrigues 轴角旋转: 将 Open3D 默认朝向 mesh 对齐到 target_dir。

    180° 对向时用垂直轴避免 arccos 数值不稳定。
    """
    d = _safe_norm(target_dir)
    s = _safe_norm(source_dir)
    if np.allclose(d, s, atol=1e-6):
        return
    if np.allclose(d, -s, atol=1e-6):
        perp = np.array([1, 0, 0]) if abs(s[0]) < 0.9 else np.array([0, 1, 0])
        axis = _safe_norm(np.cross(s, perp))
        R = o3d.geometry.get_rotation_matrix_from_axis_angle(axis * np.pi)
    else:
        axis = _safe_norm(np.cross(s, d))
        angle = np.arccos(np.clip(np.dot(s, d), -1.0, 1.0))
        R = o3d.geometry.get_rotation_matrix_from_axis_angle(axis * angle)
    mesh.rotate(R, center=(0, 0, 0))


# ═══════════════════════════════════════════════════════════════
# O3D 窗口管理
# ═══════════════════════════════════════════════════════════════

class O3DWindow:
    """Open3D 可视化窗口 — 与 PySide6 主线程共存。

    Open3D ``run()`` 会阻塞 Qt 事件循环；此处用 ``QTimer`` (~30ms) 驱动
    ``poll_events()`` + ``update_renderer()``，窗口关闭时 poll 返回 False 并停表。
    """

    def __init__(self, title="PeachPose 3D", width=800, height=600):
        self._vis = o3d.visualization.Visualizer()
        self._vis.create_window(window_name=title, width=width, height=height, visible=True)
        opt = self._vis.get_render_option()
        opt.background_color = np.array([0.95, 0.95, 0.97])
        opt.point_size = 6.0
        self._vis.get_view_control().set_zoom(0.8)
        # QTimer.timeout → _tick: 非阻塞刷新 (connect 槽函数惯用法)
        self._timer = QTimer(); self._timer.timeout.connect(self._tick)
        self._timer.setInterval(30); self._timer.start()
        self._geos = []

    def _tick(self):
        if self._vis is None: return
        if not self._vis.poll_events(): self._timer.stop()
        self._vis.update_renderer()

    def set_scene(self, main_pcd, extra_pcd=None, geometries=None):
        """替换场景中所有几何体；首帧 reset_bounding_box 以自动 framing。"""
        # 跳过空点云, 避免 Open3D "0 points" 警告
        pts = np.asarray(main_pcd.points)
        if len(pts) == 0:
            return
        for g in self._geos: self._vis.remove_geometry(g, reset_bounding_box=False)
        self._geos = [main_pcd]; self._vis.add_geometry(main_pcd, reset_bounding_box=True)
        if extra_pcd is not None:
            self._vis.add_geometry(extra_pcd, reset_bounding_box=False)
            self._geos.append(extra_pcd)
        if geometries:
            for g in geometries:
                self._vis.add_geometry(g, reset_bounding_box=False)
                self._geos.append(g)

    def close(self):
        self._timer.stop()
        if self._vis: self._vis.destroy_window(); self._vis = None


# ═══════════════════════════════════════════════════════════════
# 3D 几何体构建
# ═══════════════════════════════════════════════════════════════

def make_rgbd_pointcloud(depth_img, rgb_img, x1=0, y1=0, x2=None, y2=None, downsample=0, K=None):
    """RGB-D → Open3D 点云 (pinhole 反投影)。

    depth_scale=1000 将 uint16 毫米转为米；ROI 裁剪后 cx/cy 需减去 (x1,y1) 偏移。
    超 10 万点时可选体素下采样以保交互帧率。

    Returns:
        o3d.geometry.PointCloud — 相机系点云 (X右 Y下 Z前)
    """
    if K is None:
        K = K_AZURE  # fallback for backward compatibility
    if x2 is None: x2 = depth_img.shape[1]
    if y2 is None: y2 = depth_img.shape[0]
    rd = np.ascontiguousarray(depth_img[y1:y2, x1:x2])
    rr = np.ascontiguousarray(rgb_img[y1:y2, x1:x2])
    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
        o3d.geometry.Image(rr), o3d.geometry.Image(rd),
        depth_scale=1000.0, depth_trunc=3.0, convert_rgb_to_intensity=False)
    intr = o3d.camera.PinholeCameraIntrinsic(
        x2 - x1, y2 - y1, K["fx"], K["fy"],
        K["cx"] - x1, K["cy"] - y1)
    pcd = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd, intr)
    if downsample > 0 and len(np.asarray(pcd.points)) > 100000:
        pcd = pcd.voxel_down_sample(downsample)
    return pcd


def _make_bbox_wireframe(bbox, depth, K, ref_z=None):
    """检测框 3D 立方体线框 (青色) — 用 bbox 中心深度反投影估计尺度。"""
    x1, y1, x2, y2 = bbox
    cx_px, cy_px = (x1 + x2) // 2, (y1 + y2) // 2
    bw, bh = x2 - x1, y2 - y1
    if bw < 5 or bh < 5: return None
    if ref_z is not None and ref_z > 0:
        z = ref_z
    else:
        d_vals = depth[max(0, cy_px - 2):min(depth.shape[0], cy_px + 3),
                       max(0, cx_px - 2):min(depth.shape[1], cx_px + 3)]
        d_vals = d_vals[(d_vals > 0) & (d_vals < 65535)]
        z = np.median(d_vals) / 1000.0 if len(d_vals) > 0 else 1.0  # mm → m
    # pinhole: 像素中心 → 相机系 (cx,cy,cz)
    cx = (cx_px - K["cx"]) * z / K["fx"]
    cy = (cy_px - K["cy"]) * z / K["fy"]
    cz = z
    sx = bw * z / K["fx"] * 0.5
    sy = bh * z / K["fy"] * 0.5
    sz = max(sx, sy) * 0.8
    c = np.array([cx, cy, cz])
    corners = np.array([
        c + [-sx, -sy, -sz], c + [sx, -sy, -sz], c + [sx, sy, -sz], c + [-sx, sy, -sz],
        c + [-sx, -sy, sz], c + [sx, -sy, sz], c + [sx, sy, sz], c + [-sx, sy, sz],
    ])
    edges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
             (0, 4), (1, 5), (2, 6), (3, 7)]
    ls = o3d.geometry.LineSet()
    ls.points = o3d.utility.Vector3dVector(corners)
    ls.lines = o3d.utility.Vector2iVector(edges)
    ls.paint_uniform_color([0, 0.9, 0.9])
    return ls


def _make_sphere_wireframe(center, radius, color=(0.0, 0.7, 0.0)):
    """球体线框 (桃子拟合, 仅可视化参考)。LineSet 确保始终可见。"""
    mesh = o3d.geometry.TriangleMesh.create_sphere(radius=radius, resolution=16)
    mesh.translate(center)
    wire = o3d.geometry.LineSet.create_from_triangle_mesh(mesh)
    wire.paint_uniform_color(color)
    return wire


# ═══════════════════════════════════════════════════════════════
# 圆柱工具可视化 — 抓取位姿的直接几何表达
# ═══════════════════════════════════════════════════════════════

def _make_cylinder_tool(entry_start, Z_tool, travel_distance,
                        D_inner=0.060, D_bag_upper=None,
                        color=(1.0, 0.55, 0.0)):
    """从抓取位姿参数直接绘制空心圆柱工具。

    圆柱 = 抓取位姿的完整几何表达:
      圆柱顶面圆心  =  entry_start  =  末端 TCP
      圆柱轴线      =  Z_tool       =  直线套入方向
      圆柱直径      =  D_inner      =  工具内径
      圆柱长度      =  travel_distance = 行程

    Args:
        entry_start: (3,) 圆柱入口起点 = TCP 位置
        Z_tool: (3,) 归一化工具轴方向
        travel_distance: 行程距离 (m) = 圆柱长度
        D_inner: 工具内径 (m) = 圆柱直径
        D_bag_upper: 保守袋体直径上界 (m), 用于显示包络参考
        color: 圆柱线框颜色

    Returns:
        geometries: Open3D 几何体列表
    """
    geos = []
    entry_start = np.asarray(entry_start, dtype=np.float64)
    Z = _safe_norm(np.asarray(Z_tool, dtype=np.float64))
    radius = D_inner * 0.5
    half_h = max(travel_distance, 0.01) * 0.5
    center = entry_start + Z * half_h

    # ── 1. 空心圆柱线框 ──
    cyl = o3d.geometry.TriangleMesh.create_cylinder(
        radius=radius, height=half_h * 2.0, resolution=32)
    _rotate_mesh_to_dir(cyl, Z, source_dir=(0, 0, 1))
    cyl.translate(center)
    wire = o3d.geometry.LineSet.create_from_triangle_mesh(cyl)
    wire.paint_uniform_color(color)
    geos.append(wire)

    # ── 2. 入口圆环 (金色, 在 entry_start 处) = TCP 位置 ──
    u, w = _orthogonal_basis(Z)
    n_ring = 24
    ring_pts = []
    for i in range(n_ring):
        theta = 2 * np.pi * i / n_ring
        pt = entry_start + radius * (np.cos(theta) * u + np.sin(theta) * w)
        ring_pts.append(pt)
    ring_ls = o3d.geometry.LineSet()
    ring_ls.points = o3d.utility.Vector3dVector(ring_pts)
    ring_ls.lines = o3d.utility.Vector2iVector(
        [[i, (i + 1) % n_ring] for i in range(n_ring)])
    ring_ls.paint_uniform_color((1.0, 0.8, 0.0))
    geos.append(ring_ls)

    # ── 3. 出口圆环 (灰色, 在行程终点) ──
    exit_pt = entry_start + Z * travel_distance
    exit_ring_pts = []
    for i in range(n_ring):
        theta = 2 * np.pi * i / n_ring
        pt = exit_pt + radius * (np.cos(theta) * u + np.sin(theta) * w)
        exit_ring_pts.append(pt)
    exit_ls = o3d.geometry.LineSet()
    exit_ls.points = o3d.utility.Vector3dVector(exit_ring_pts)
    exit_ls.lines = o3d.utility.Vector2iVector(
        [[i, (i + 1) % n_ring] for i in range(n_ring)])
    exit_ls.paint_uniform_color((0.7, 0.7, 0.7))
    geos.append(exit_ls)

    # ── 4. 袋体保守包络虚线 (可选) ──
    if D_bag_upper is not None and D_bag_upper > 0:
        bag_r = D_bag_upper * 0.5
        bag_ring_pts = []
        for i in range(n_ring):
            theta = 2 * np.pi * i / n_ring
            pt = entry_start + bag_r * (np.cos(theta) * u + np.sin(theta) * w)
            bag_ring_pts.append(pt)
        bag_ls = o3d.geometry.LineSet()
        bag_ls.points = o3d.utility.Vector3dVector(bag_ring_pts)
        bag_ls.lines = o3d.utility.Vector2iVector(
            [[i, (i + 1) % n_ring] for i in range(0, n_ring, 2)])  # 虚线: 每隔一个
        bag_ls.paint_uniform_color((1.0, 0.6, 0.6))
        geos.append(bag_ls)

    return geos


# ═══════════════════════════════════════════════════════════════
# 3D 窗口更新
# ═══════════════════════════════════════════════════════════════

def update_3d_windows(o3d_views, selected_peach, dataset_dir, img_id, K=None):
    """根据当前选中 ``PeachResult`` 刷新 O3D 窗口（只更新存在的窗口）。

    "全场景点云"(可选) | "ROI点云(扩大)" | "ROI滤波+拟合"：体素滤波 + 球体参考/圆柱工具/抓取坐标系。
    有球体参考或安全管线 ACCEPT 的 ``grasp_ref_3d`` 任一即更新。

    Args:
        o3d_views: {标题: O3DWindow}
        selected_peach: PeachResult 或 None
        dataset_dir: 含 rgb/ depth/ 子目录的数据集根
        img_id: 帧文件名 (无扩展名)
    """
    if K is None:
        K = K_AZURE  # fallback for backward compatibility
    has_sphere = (selected_peach is not None
                  and selected_peach.center_3d is not None)
    has_grasp = (selected_peach is not None
                 and selected_peach.grasp_ref_3d is not None
                 and selected_peach.grasp_ref_3d.entry_start is not None)
    if not (has_sphere or has_grasp):
        return
    r = selected_peach; x1, y1, x2, y2 = r.bbox; m = 40
    rgb_raw = cv2.imread(str(dataset_dir / "rgb" / f"{img_id}.png"))
    depth = cv2.imread(str(dataset_dir / "depth" / f"{img_id}.png"), cv2.IMREAD_UNCHANGED)
    if rgb_raw is None or depth is None: return
    rgb = cv2.cvtColor(rgb_raw, cv2.COLOR_BGR2RGB)

    ref_z = r.center_3d[2] if r.center_3d is not None else None
    bbox = _make_bbox_wireframe(r.bbox, depth, K, ref_z=ref_z)

    # ── 全场景点云（可选窗口，存在才更新） ──
    if "全场景点云" in o3d_views:
        full = make_rgbd_pointcloud(depth, rgb, downsample=0.008, K=K)
        g1 = [o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.15)]
        if bbox: g1.append(bbox)
        o3d_views["全场景点云"].set_scene(full, None, g1)

    # ── ROI 扩大 ──
    x1e, y1e = max(0, x1 - m), max(0, y1 - m)
    x2e, y2e = min(depth.shape[1], x2 + m), min(depth.shape[0], y2 + m)
    raw = make_rgbd_pointcloud(depth, rgb, x1e, y1e, x2e, y2e, K=K)
    if "ROI点云(扩大)" in o3d_views:
        g2 = [o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.12)]
        if bbox: g2.append(bbox)
        o3d_views["ROI点云(扩大)"].set_scene(raw, None, g2)

    if "ROI滤波+拟合" not in o3d_views:
        return
    # ── 体素滤波 + 拟合标记 ──
    pr = np.asarray(raw.points); cr = np.asarray(raw.colors)
    filt = to_open3d_pointcloud(pr, voxel_size=0.003, remove_outliers=True)
    pf = np.asarray(filt.points)
    if len(pf) > 0 and len(pr) > 0:
        # cKDTree 最近邻: 滤波后点云找回原 RGB 颜色 (索引 ix 与 pf 一一对应)
        _, ix = cKDTree(pr).query(pf)
        filt.colors = o3d.utility.Vector3dVector(cr[ix])
    g3 = [o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.12)]
    if bbox: g3.append(bbox)

    # ── 球体线框 (桃子拟合, 绿色, 仅可视化参考) ──
    if r.center_3d is not None and r.radius_m > 0:
        g3.append(_make_sphere_wireframe(r.center_3d, r.radius_m))

    # ── 圆柱工具 (安全管线 ACCEPT 结果) ──
    has_grasp = (r.grasp_ref_3d is not None
                 and r.grasp_ref_3d.entry_start is not None
                 and r.grasp_ref_3d.translation_direction is not None)

    if has_grasp:
        iref = r.grasp_ref_3d
        D_bag = getattr(iref, 'bag_diameter_upper_m', None)
        if D_bag is not None and D_bag <= 0:
            D_bag = None
        cyl_geos = _make_cylinder_tool(
            iref.entry_start, iref.translation_direction,
            max(iref.suggested_travel_m, 0.01),
            D_inner=TOOL_GEOMETRY.D_inner,
            D_bag_upper=D_bag,
            color=KEYPOINT_COLORS["cylinder"]["rgb3d"])
        g3.extend(cyl_geos)

        # ── 坐标系1: 袋底 (P_bottom) — 4×4 齐次变换 [R|t] ──
        if iref.bag_bottom is not None and iref.orientation is not None:
            frame_bottom = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.06)
            T = np.eye(4)
            T[:3, :3] = iref.orientation  # 抓取系旋转 (列向量为 Xg,Yg,Zg)
            T[:3, 3] = iref.bag_bottom
            frame_bottom.transform(T)
            g3.append(frame_bottom)

        # ── 坐标系2: 行程终点 (P_entry + travel × Zg) ──
        if iref.suggested_travel_end is not None and iref.orientation is not None:
            frame_end = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.06)
            T = np.eye(4)
            T[:3, :3] = iref.orientation
            T[:3, 3] = iref.suggested_travel_end
            frame_end.transform(T)
            g3.append(frame_end)

    o3d_views["ROI滤波+拟合"].set_scene(filt, None, g3)
