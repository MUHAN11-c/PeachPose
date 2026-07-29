"""相机系 3D 点 → Open3D 点云转换（可视化用）。

管线位置:
  主路线的反投影在 pipeline.py 内部完成；本模块只保留 GUI 3D 可视化所需的
  NumPy → Open3D 点云转换。

核心理论 (针孔相机 / pinhole):
  像素 (u, v) 与深度 Z（米）反投影到相机系:
    X = (u - cx) * Z / fx
    Y = (v - cy) * Z / fy
    Z = Z
  坐标系为 ROS optical frame: X 右、Y 下、Z 前。

数据约定:
  - Azure Kinect 等深度图通常为 uint16，单位毫米；反投影前需 /1000 转为米。
  - 0 与 65535 常表示无效深度，应用布尔掩码剔除。

参见: docs/architecture.md — 「感知管线」「坐标系」
"""
import numpy as np
import open3d as o3d


def to_open3d_pointcloud(points, voxel_size=0.002, remove_outliers=True, nb_neighbors=20, std_ratio=2.0):
    """NumPy (N,3) → Open3D PointCloud，可选体素下采样与统计离群剔除。

    理论:
      - voxel_down_sample: 按体素网格合并近邻点，降低密度、加速后续拟合。
      - statistical outlier: 相对邻域平均距离过大的点视为噪声并删除。

    Args:
        points: (N, 3) 相机系点，单位 m
        voxel_size: 体素边长 (m)；≤0 或点数过少则跳过
        remove_outliers: 是否做统计滤波
        nb_neighbors, std_ratio: Open3D 统计离群参数

    Returns:
        open3d.geometry.PointCloud
    """
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points.astype(np.float64))
    if voxel_size and voxel_size > 0 and len(points) > 50:
        pcd = pcd.voxel_down_sample(voxel_size)
    if remove_outliers and len(np.asarray(pcd.points)) > nb_neighbors:
        pcd, _ = pcd.remove_statistical_outlier(
            nb_neighbors=nb_neighbors, std_ratio=std_ratio
        )
    return pcd
