"""Utility functions for wx250s evaluation.

This module contains helper functions to avoid dependencies on external packages.
"""

import numpy as np
import math
from typing import List, Tuple


def rotation_matrix_to_euler_angles(R):
    """
    Calculates rotation matrix to euler angles.
    The result is the same as MATLAB except the order
    of the euler angles (x and z are swapped).

    Args:
        R: 3x3 rotation matrix

    Returns:
        np.array: Euler angles [roll, pitch, yaw] in radians
    """
    sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    singular = sy < 1e-6

    if not singular:
        x = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(-R[2, 0], sy)
        z = math.atan2(R[1, 0], R[0, 0])
    else:
        x = math.atan2(-R[1, 2], R[1, 1])
        y = math.atan2(-R[2, 0], sy)
        z = 0

    return np.array([x, y, z])


def euler_angles_to_rotation_matrix(roll, pitch, yaw):
    """
    Convert euler angles to rotation matrix.

    Args:
        roll: Roll angle in radians
        pitch: Pitch angle in radians
        yaw: Yaw angle in radians

    Returns:
        np.array: 3x3 rotation matrix
    """
    R_x = np.array(
        [
            [1, 0, 0],
            [0, math.cos(roll), -math.sin(roll)],
            [0, math.sin(roll), math.cos(roll)],
        ]
    )

    R_y = np.array(
        [
            [math.cos(pitch), 0, math.sin(pitch)],
            [0, 1, 0],
            [-math.sin(pitch), 0, math.cos(pitch)],
        ]
    )

    R_z = np.array(
        [
            [math.cos(yaw), -math.sin(yaw), 0],
            [math.sin(yaw), math.cos(yaw), 0],
            [0, 0, 1],
        ]
    )

    return np.dot(R_z, np.dot(R_y, R_x))


def rotation_vector_to_matrix(rotation_vector):
    """
    Convert a rotation vector (axis-angle representation) to a rotation matrix.
    For small angles, this is approximately equivalent to a skew-symmetric matrix.

    Args:
        rotation_vector: 3D numpy array [rx, ry, rz] representing rotation about each axis

    Returns:
        np.array: 3x3 rotation matrix
    """
    rx, ry, rz = rotation_vector

    # For small angles, we can use the approximation R = I + [w]_x
    # where [w]_x is the skew-symmetric matrix of the rotation vector
    # This is more accurate for incremental rotations than Euler angle addition

    # Create skew-symmetric matrix
    skew_symmetric = np.array([[0, -rz, ry], [rz, 0, -rx], [-ry, rx, 0]])

    # For small angles: R ≈ I + [w]_x + 0.5*[w]_x^2
    # This is the first few terms of Rodrigues' rotation formula
    angle = np.linalg.norm(rotation_vector)

    if angle < 1e-8:
        # For very small angles, use linear approximation
        return np.eye(3) + skew_symmetric
    else:
        # Use Rodrigues' rotation formula for better accuracy
        axis = rotation_vector / angle
        K = np.array(
            [[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]]
        )

        R = np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * np.dot(K, K)
        return R

# =========================
#  旋转相关工具函数
# =========================

def quat_to_axis_angle(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """Quaternion -> axis-angle 向量 (rx, ry, rz) = axis * angle."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        raise ValueError("Quaternion has zero norm")
    qx /= norm
    qy /= norm
    qz /= norm
    qw /= norm

    # 防止数值误差导致 acos 域错误
    qw = max(min(qw, 1.0), -1.0)
    angle = 2.0 * math.acos(qw)
    sin_half = math.sqrt(max(1.0 - qw * qw, 0.0))

    if sin_half < 1e-8:
        # 旋转角度非常小，近似为零旋转，轴随便取一个
        axis = (1.0, 0.0, 0.0)
    else:
        axis = (qx / sin_half, qy / sin_half, qz / sin_half)

    rx = axis[0] * angle
    ry = axis[1] * angle
    rz = axis[2] * angle
    return rx, ry, rz


def quat_to_euler_xyz(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """Quaternion -> Euler angles (roll, pitch, yaw)，弧度制，XYZ / RPY."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        raise ValueError("Quaternion has zero norm")
    qx /= norm
    qy /= norm
    qz /= norm
    qw /= norm

    # roll (x-axis)
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # pitch (y-axis)
    sinp = 2.0 * (qw * qy - qz * qx)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    # yaw (z-axis)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cos_y_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cos_y_cosp)

    return roll, pitch, yaw


def axis_angle_to_euler_xyz(rx: float, ry: float, rz: float) -> Tuple[float, float, float]:
    """Axis-angle 向量 (rx, ry, rz) -> 欧拉角 (roll, pitch, yaw)，弧度制，XYZ / RPY.

    向量解释为：
        v = (rx, ry, rz) = axis * angle
        angle = ||v||
        axis  = v / angle
    """
    angle = math.sqrt(rx * rx + ry * ry + rz * rz)
    if angle < 1e-8:
        # 非常小的旋转，近似为 0
        return 0.0, 0.0, 0.0

    # 单位旋转轴
    ax = rx / angle
    ay = ry / angle
    az = rz / angle

    # Rodrigues 公式生成旋转矩阵
    c = math.cos(angle)
    s = math.sin(angle)
    C = 1.0 - c

    # 旋转矩阵 R（按数学上的 R[row][col] 展开）
    R00 = c + ax * ax * C
    R01 = ax * ay * C - az * s
    R02 = ax * az * C + ay * s

    R10 = ay * ax * C + az * s
    R11 = c + ay * ay * C
    R12 = ay * az * C - ax * s

    R20 = az * ax * C - ay * s
    R21 = az * ay * C + ax * s
    R22 = c + az * az * C

    # 从旋转矩阵取 XYZ / RPY，一套常用的形式：
    #   pitch = asin(-R20)
    #   roll  = atan2(R21, R22)
    #   yaw   = atan2(R10, R00)

    # pitch (y)
    if abs(R20) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, -R20)
    else:
        pitch = math.asin(-R20)

    # roll (x)
    roll = math.atan2(R21, R22)

    # yaw (z)
    yaw = math.atan2(R10, R00)

    return roll, pitch, yaw


def euler_angle_to_axis_angle(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float]:
    """欧拉角 (roll, pitch, yaw) -> Axis-angle 向量 (rx, ry, rz)，弧度制，XYZ / RPY.

    向量解释为：
        v = (rx, ry, rz) = axis * angle
        angle = ||v||
        axis  = v / angle
    """
    # 先从欧拉角生成旋转矩阵
    R = euler_angles_to_rotation_matrix(roll, pitch, yaw)

    # 然后从旋转矩阵提取 axis-angle
    angle = math.acos((R[0, 0] + R[1, 1] + R[2, 2] - 1.0) / 2.0)

    if abs(angle) < 1e-8:
        # 非常小的旋转，近似为 0
        return 0.0, 0.0, 0.0

    denom = 2.0 * math.sin(angle)
    rx = (R[2, 1] - R[1, 2]) / denom
    ry = (R[0, 2] - R[2, 0]) / denom
    rz = (R[1, 0] - R[0, 1]) / denom

    # axis * angle
    return rx * angle, ry * angle, rz * angle
