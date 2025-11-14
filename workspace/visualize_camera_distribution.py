#!/usr/bin/env python3
"""
COLMAP相机位姿分布可视化脚本

功能：
- 读取COLMAP的images.txt文件
- 提取所有相机位置
- 计算相机分布的中心和半径
- 3D可视化展示（使用PCA自动检测主平面）
- 输出建议的过滤半径参数
- 保存建议参数供过滤脚本自动使用

使用方法：
    conda activate Kokoro_Pytorch
    python visualize_camera_distribution.py --input_dir ../sparse/0

作者：Claude Code
日期：2025-11-13
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from sklearn.decomposition import PCA
import argparse
import json
from pathlib import Path
from datetime import datetime


def quaternion_to_rotation_matrix(qw, qx, qy, qz):
    """
    将四元数转换为旋转矩阵

    Args:
        qw, qx, qy, qz: 四元数分量

    Returns:
        3x3 旋转矩阵
    """
    # 归一化四元数
    norm = np.sqrt(qw**2 + qx**2 + qy**2 + qz**2)
    qw, qx, qy, qz = qw/norm, qx/norm, qy/norm, qz/norm

    # 构建旋转矩阵
    R = np.array([
        [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qw*qz), 2*(qx*qz + qw*qy)],
        [2*(qx*qy + qw*qz), 1 - 2*(qx**2 + qz**2), 2*(qy*qz - qw*qx)],
        [2*(qx*qz - qw*qy), 2*(qy*qz + qw*qx), 1 - 2*(qx**2 + qy**2)]
    ])

    return R


def read_camera_positions(images_txt_path):
    """
    从images.txt读取所有相机位置

    COLMAP images.txt格式：
    # IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME

    Args:
        images_txt_path: images.txt文件路径

    Returns:
        camera_positions: Nx3 numpy数组，每行是一个相机中心位置
        image_names: 图像名称列表
    """
    camera_positions = []
    image_names = []

    with open(images_txt_path, 'r') as f:
        lines = f.readlines()

    i = 0
    while i < len(lines):
        line = lines[i].strip()

        # 跳过注释和空行
        if line.startswith('#') or len(line) == 0:
            i += 1
            continue

        # 解析IMAGE行
        parts = line.split()
        if len(parts) >= 10:
            # IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME
            qw, qx, qy, qz = map(float, parts[1:5])
            tx, ty, tz = map(float, parts[5:8])
            image_name = parts[9]

            # 计算相机中心：C = -R^T * t
            R = quaternion_to_rotation_matrix(qw, qx, qy, qz)
            t = np.array([tx, ty, tz])
            camera_center = -R.T @ t

            camera_positions.append(camera_center)
            image_names.append(image_name)

        # 下一行是POINTS2D，跳过
        i += 2

    return np.array(camera_positions), image_names


def analyze_camera_distribution(camera_positions):
    """
    分析相机位置分布

    Args:
        camera_positions: Nx3相机位置数组

    Returns:
        analysis: 包含统计信息的字典
    """
    # 计算中心
    center_mean = np.mean(camera_positions, axis=0)
    center_median = np.median(camera_positions, axis=0)

    # 计算到中心的距离（使用median作为中心）
    distances = np.linalg.norm(camera_positions - center_median, axis=1)

    # 统计半径
    radius_mean = np.mean(distances)
    radius_median = np.median(distances)
    radius_std = np.std(distances)
    radius_max = np.max(distances)
    radius_min = np.min(distances)

    # 计算变异系数（coefficient of variation）
    cv = radius_std / radius_mean if radius_mean > 0 else 0

    # 基于分布特征智能建议参数
    if cv < 0.1:
        # 相机分布很紧密，建议更小的系数
        suggested_scale = 0.6
        suggestion_reason = "相机分布紧密，建议较小的过滤半径"
    elif cv > 0.25:
        # 相机分布很分散，建议更大的系数
        suggested_scale = 0.8
        suggestion_reason = "相机分布分散，建议较大的过滤半径"
    else:
        # 正常分布
        suggested_scale = 0.7
        suggestion_reason = "相机分布均匀，使用标准过滤半径"

    analysis = {
        'n_cameras': len(camera_positions),
        'center_mean': center_mean,
        'center_median': center_median,
        'radius_mean': radius_mean,
        'radius_median': radius_median,
        'radius_std': radius_std,
        'radius_max': radius_max,
        'radius_min': radius_min,
        'distances': distances,
        'cv': cv,
        'suggested_scale': suggested_scale,
        'suggestion_reason': suggestion_reason
    }

    return analysis


def compute_principal_plane(camera_positions, center):
    """
    使用PCA计算相机分布的主平面

    Args:
        camera_positions: Nx3相机位置数组
        center: 中心点

    Returns:
        pca_components: 前两个主成分（定义主平面）
        explained_variance: 解释方差比例
    """
    # 中心化
    centered_positions = camera_positions - center

    # PCA
    pca = PCA(n_components=3)
    pca.fit(centered_positions)

    return pca.components_[:2], pca.explained_variance_ratio_


def visualize_camera_distribution(camera_positions, analysis):
    """
    3D可视化相机分布（使用PCA检测主平面）

    Args:
        camera_positions: Nx3相机位置数组
        analysis: 分析结果字典
    """
    center = analysis['center_median']
    suggested_radius = analysis['radius_mean'] * analysis['suggested_scale']

    # 计算主平面
    principal_plane, variance_ratio = compute_principal_plane(camera_positions, center)

    # 投影到主平面
    centered_positions = camera_positions - center
    projected_2d = centered_positions @ principal_plane.T

    fig = plt.figure(figsize=(15, 5))

    # 子图1：3D散点图
    ax1 = fig.add_subplot(131, projection='3d')
    ax1.scatter(camera_positions[:, 0], camera_positions[:, 1], camera_positions[:, 2],
                c='blue', marker='o', s=20, alpha=0.6, label='Camera positions')

    # 绘制中心点
    ax1.scatter([center[0]], [center[1]], [center[2]],
                c='red', marker='*', s=200, label='Center (median)')

    # 绘制建议的过滤半径球体
    u = np.linspace(0, 2 * np.pi, 30)
    v = np.linspace(0, np.pi, 30)
    x = center[0] + suggested_radius * np.outer(np.cos(u), np.sin(v))
    y = center[1] + suggested_radius * np.outer(np.sin(u), np.sin(v))
    z = center[2] + suggested_radius * np.outer(np.ones(np.size(u)), np.cos(v))
    ax1.plot_surface(x, y, z, alpha=0.2, color='green')

    ax1.set_xlabel('X')
    ax1.set_ylabel('Y')
    ax1.set_zlabel('Z')
    ax1.set_title('Camera Distribution (3D View)')
    ax1.legend()

    # 子图2：距离分布直方图
    ax2 = fig.add_subplot(132)
    ax2.hist(analysis['distances'], bins=30, alpha=0.7, color='blue', edgecolor='black')
    ax2.axvline(analysis['radius_mean'], color='red', linestyle='--', linewidth=2,
                label=f'Camera radius: {analysis["radius_mean"]:.3f}')
    ax2.axvline(suggested_radius, color='green', linestyle='--', linewidth=2,
                label=f'Filter radius: {suggested_radius:.3f}')
    ax2.set_xlabel('Distance from Center')
    ax2.set_ylabel('Count')
    ax2.set_title('Camera Distance Distribution')
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    # 子图3：主平面投影图（正确的俯视图）
    ax3 = fig.add_subplot(133)
    ax3.scatter(projected_2d[:, 0], projected_2d[:, 1],
                c='blue', marker='o', s=20, alpha=0.6, label='Cameras')
    ax3.scatter([0], [0],
                c='red', marker='*', s=200, label='Center')

    # 绘制圆圈（建议半径）
    circle = plt.Circle((0, 0), suggested_radius,
                       fill=False, color='green', linestyle='--', linewidth=2,
                       label=f'Filter radius ({analysis["suggested_scale"]*100:.0f}%)')
    ax3.add_patch(circle)

    # 绘制相机半径圆圈（参考）
    circle_cam = plt.Circle((0, 0), analysis['radius_mean'],
                           fill=False, color='red', linestyle=':', linewidth=1,
                           alpha=0.5, label='Camera radius (100%)')
    ax3.add_patch(circle_cam)

    ax3.set_xlabel(f'PC1 ({variance_ratio[0]*100:.1f}%)')
    ax3.set_ylabel(f'PC2 ({variance_ratio[1]*100:.1f}%)')
    ax3.set_title('Camera Distribution (Principal Plane View)')
    ax3.axis('equal')
    ax3.legend()
    ax3.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.show()


def print_analysis_report(analysis):
    """
    打印分析报告

    Args:
        analysis: 分析结果字典
    """
    print("\n" + "="*60)
    print("Camera Distribution Analysis Report")
    print("="*60)

    print(f"\n📷 Total cameras: {analysis['n_cameras']}")

    print(f"\n📍 Center position (median):")
    print(f"   X: {analysis['center_median'][0]:.6f}")
    print(f"   Y: {analysis['center_median'][1]:.6f}")
    print(f"   Z: {analysis['center_median'][2]:.6f}")

    print(f"\n📏 Camera distribution radius:")
    print(f"   Mean:   {analysis['radius_mean']:.6f}  ← 相机圆的平均半径")
    print(f"   Median: {analysis['radius_median']:.6f}")
    print(f"   Std:    {analysis['radius_std']:.6f}")
    print(f"   CV:     {analysis['cv']:.3f}  (变异系数)")
    print(f"   Range:  [{analysis['radius_min']:.6f}, {analysis['radius_max']:.6f}]")

    print(f"\n🎯 Recommended filter parameters:")
    print(f"   基于几何关系的建议：")
    print(f"   - Camera radius (R):     {analysis['radius_mean']:.6f}")
    print(f"   - Suggested scale:       {analysis['suggested_scale']}  ← 推荐")
    print(f"   - Filter radius:         {analysis['radius_mean'] * analysis['suggested_scale']:.6f}")
    print(f"   - Reason: {analysis['suggestion_reason']}")

    print(f"\n📐 Alternative scale options (based on geometry):")
    scales = [0.5, 0.6, 0.7, 0.8, 0.9]
    for scale in scales:
        radius = analysis['radius_mean'] * scale
        marker = " ← AUTO" if scale == analysis['suggested_scale'] else ""
        print(f"   {scale*100:.0f}% scale: {radius:.6f}  (= {scale} × R_camera){marker}")

    print(f"\n💡 Next step:")
    print(f"   python filter_pointcloud_by_radius.py --input_dir ../sparse/0")
    print(f"   (将自动使用建议的 radius_scale={analysis['suggested_scale']})")

    print(f"\n   或手动指定参数：")
    print(f"   python filter_pointcloud_by_radius.py \\")
    print(f"       --input_dir ../sparse/0 \\")
    print(f"       --radius_scale {analysis['suggested_scale']}")

    print("\n" + "="*60 + "\n")


def save_config(analysis, input_dir, output_path):
    """
    保存建议参数到配置文件

    Args:
        analysis: 分析结果字典
        input_dir: 输入目录
        output_path: 配置文件保存路径
    """
    config = {
        'timestamp': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
        'input_dir': str(input_dir.absolute()),
        'center': analysis['center_median'].tolist(),
        'camera_radius_mean': float(analysis['radius_mean']),
        'camera_radius_std': float(analysis['radius_std']),
        'cv': float(analysis['cv']),
        'suggested_radius_scale': float(analysis['suggested_scale']),
        'suggested_filter_radius': float(analysis['radius_mean'] * analysis['suggested_scale']),
        'suggestion_reason': analysis['suggestion_reason'],
        'n_cameras': int(analysis['n_cameras'])
    }

    with open(output_path, 'w', encoding='utf-8') as f:
        json.dump(config, f, indent=2, ensure_ascii=False)

    return config


def main():
    parser = argparse.ArgumentParser(description='可视化COLMAP相机位姿分布并生成过滤参数建议')
    parser.add_argument('--input_dir', type=str, required=True,
                        help='COLMAP重建结果文件夹路径（包含images.txt）')

    args = parser.parse_args()

    # 检查输入路径
    input_dir = Path(args.input_dir)
    images_txt = input_dir / 'images.txt'

    if not images_txt.exists():
        print(f"❌ 错误：找不到文件 {images_txt}")
        print(f"   请确认输入路径正确")
        return

    print(f"📂 读取相机位姿: {images_txt}")

    # 读取相机位置
    camera_positions, image_names = read_camera_positions(images_txt)

    print(f"✅ 成功读取 {len(camera_positions)} 个相机位置")

    # 分析分布
    analysis = analyze_camera_distribution(camera_positions)

    # 打印报告
    print_analysis_report(analysis)

    # 保存配置
    script_dir = Path(__file__).parent
    config_path = script_dir / '.filter_config.json'
    save_config(analysis, input_dir, config_path)
    print(f"✅ 建议参数已保存到: {config_path}")
    print(f"   过滤脚本将自动读取此配置\n")

    # 可视化
    print("📊 正在生成可视化...")
    print("   注意：俯视图使用PCA自动检测的主平面，应该显示为圆形")
    visualize_camera_distribution(camera_positions, analysis)


if __name__ == '__main__':
    main()
