"""点云处理模块：深度图转点云、点云滤波"""
import numpy as np
import open3d as o3d
from sensor_msgs.msg import PointCloud2
from multi_modal_grasping.utils.ros_utils import ros_utils

def depth_to_point_cloud_open3d(depth_img, calib_data):
    """使用Open3D将深度图转点云"""
    fx = calib_data["fx"]
    fy = calib_data["fy"]
    cx = calib_data["cx"]
    cy = calib_data["cy"]
    # 创建内参
    intrinsic = o3d.camera.PinholeCameraIntrinsic()
    intrinsic.set_intrinsics(depth_img.shape[1], depth_img.shape[0], fx, fy, cx, cy)
    # 转换为Open3D点云
    pcd = o3d.geometry.PointCloud.create_from_depth_image(
        o3d.geometry.Image(depth_img),
        intrinsic,
        depth_scale=1000.0,
        depth_trunc=10.0
    )
    return pcd

def filter_point_cloud(pcd, voxel_size=0.01, nb_neighbors=20, std_ratio=2.0):
    """点云滤波：下采样+离群点去除"""
    # 体素下采样
    pcd_down = pcd.voxel_down_sample(voxel_size=voxel_size)
    # 离群点去除
    cl, ind = pcd_down.remove_statistical_outlier(nb_neighbors=nb_neighbors, std_ratio=std_ratio)
    pcd_filtered = pcd_down.select_by_index(ind)
    return pcd_filtered

def point_cloud2_to_open3d(pc2_msg):
    """ROS PointCloud2转Open3D点云"""
    import sensor_msgs.point_cloud2 as pc2
    points = pc2.read_points(pc2_msg, field_names=("x", "y", "z"), skip_nans=True)
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(np.array(list(points)))
    return pcd

def open3d_to_point_cloud2(pcd, frame_id, stamp):
    """Open3D点云转ROS PointCloud2"""
    points = np.asarray(pcd.points)
    # 添加RGBA（默认255）
    points = np.hstack((points, np.ones((points.shape[0], 1)) * 255))
    # 构建PointCloud2消息
    header = rospy.Header()
    header.stamp = stamp
    header.frame_id = frame_id
    fields = [
        PointCloud2._fields['x'],
        PointCloud2._fields['y'],
        PointCloud2._fields['z'],
        PointCloud2._fields['rgba'],
    ]
    return pc2.create_cloud(header, fields, points)