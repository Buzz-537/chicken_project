#!/usr/bin/env python3
"""
COLMAP点云半径过滤脚本

功能：
- 从images.txt自动计算相机分布的中心和半径
- 根据设定的半径阈值过滤points3D.txt
- 保留半径内的点，删除外围噪点
- 复制其他COLMAP文件，创建完整的过滤后重建结果
- 自动读取可视化脚本生成的建议参数

使用方法：
    # 自动使用建议参数
    conda activate Kokoro_Pytorch
    python filter_pointcloud_by_radius.py --input_dir ../sparse/0

    # 或手动指定参数
    python filter_pointcloud_by_radius.py --input_dir ../sparse/0 --radius_scale 0.6

作者：Claude Code
日期：2025-11-13
"""

import numpy as np
import argparse
import shutil
import json
from pathlib import Path
from datetime import datetime


def quaternion_to_rotation_matrix(qw, qx, qy, qz):
    """将四元数转换为旋转矩阵"""
    norm = np.sqrt(qw**2 + qx**2 + qy**2 + qz**2)
    qw, qx, qy, qz = qw/norm, qx/norm, qy/norm, qz/norm

    R = np.array([
        [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qw*qz), 2*(qx*qz + qw*qy)],
        [2*(qx*qy + qw*qz), 1 - 2*(qx**2 + qz**2), 2*(qy*qz - qw*qx)],
        [2*(qx*qz - qw*qy), 2*(qy*qz + qw*qx), 1 - 2*(qx**2 + qy**2)]
    ])

    return R


def load_config(config_path):
    """
    读取可视化脚本生成的配置文件

    Args:
        config_path: .filter_config.json文件路径

    Returns:
        config: 配置字典，如果文件不存在返回None
    """
    if not config_path.exists():
        return None

    try:
        with open(config_path, 'r', encoding='utf-8') as f:
            config = json.load(f)
        return config
    except Exception as e:
        print(f"⚠️  警告：无法读取配置文件 {config_path}: {e}")
        return None


def read_camera_positions(images_txt_path):
    """从images.txt读取所有相机位置"""
    camera_positions = []

    with open(images_txt_path, 'r') as f:
        lines = f.readlines()

    i = 0
    while i < len(lines):
        line = lines[i].strip()

        if line.startswith('#') or len(line) == 0:
            i += 1
            continue

        parts = line.split()
        if len(parts) >= 10:
            qw, qx, qy, qz = map(float, parts[1:5])
            tx, ty, tz = map(float, parts[5:8])

            R = quaternion_to_rotation_matrix(qw, qx, qy, qz)
            t = np.array([tx, ty, tz])
            camera_center = -R.T @ t

            camera_positions.append(camera_center)

        i += 2

    return np.array(camera_positions)


def calculate_filter_parameters(camera_positions, radius_scale=0.7, center_method='median'):
    """
    计算过滤参数

    Args:
        camera_positions: Nx3相机位置数组
        radius_scale: 半径缩放系数（0.0-1.0）
        center_method: 中心计算方法（'mean' 或 'median'）

    Returns:
        center: 中心点坐标
        filter_radius: 过滤半径
        camera_radius_mean: 相机平均半径（用于统计）
    """
    # 计算中心
    if center_method == 'median':
        center = np.median(camera_positions, axis=0)
    else:
        center = np.mean(camera_positions, axis=0)

    # 计算到中心的距离
    distances = np.linalg.norm(camera_positions - center, axis=1)

    # 计算半径
    camera_radius_mean = np.mean(distances)
    filter_radius = camera_radius_mean * radius_scale

    return center, filter_radius, camera_radius_mean


def filter_points3d_file(input_file, output_file, center, radius,
                         max_error=None, min_track_length=None):
    """
    过滤points3D.txt文件

    Args:
        input_file: 输入points3D.txt路径
        output_file: 输出points3D.txt路径
        center: 中心点坐标
        radius: 过滤半径
        max_error: 最大重投影误差（可选）
        min_track_length: 最小track length（可选）

    Returns:
        stats: 统计信息字典
    """
    kept_points = 0
    removed_by_radius = 0
    removed_by_error = 0
    removed_by_track = 0

    with open(input_file, 'r') as f_in, open(output_file, 'w') as f_out:
        for line in f_in:
            # 保留注释行和空行
            if line.startswith('#') or len(line.strip()) == 0:
                f_out.write(line)
                continue

            # 解析点云数据
            # POINT3D_ID X Y Z R G B ERROR TRACK[]
            parts = line.strip().split()
            if len(parts) < 8:
                continue

            point_id = parts[0]
            x, y, z = map(float, parts[1:4])
            r, g, b = map(int, parts[4:7])
            error = float(parts[7])
            track = parts[8:]

            # 计算距离
            point_pos = np.array([x, y, z])
            distance = np.linalg.norm(point_pos - center)

            # 应用过滤条件
            keep = True

            # 半径过滤
            if distance > radius:
                keep = False
                removed_by_radius += 1

            # 误差过滤（可选）
            if keep and max_error is not None and error > max_error:
                keep = False
                removed_by_error += 1

            # track length过滤（可选）
            if keep and min_track_length is not None:
                track_length = len(track) // 2  # TRACK是 (X, Y, IMAGE_ID) 三元组
                if track_length < min_track_length:
                    keep = False
                    removed_by_track += 1

            if keep:
                f_out.write(line)
                kept_points += 1

    stats = {
        'kept_points': kept_points,
        'removed_by_radius': removed_by_radius,
        'removed_by_error': removed_by_error,
        'removed_by_track': removed_by_track,
        'total_removed': removed_by_radius + removed_by_error + removed_by_track
    }

    return stats


def copy_other_files(input_dir, output_dir):
    """
    复制其他COLMAP文件

    Args:
        input_dir: 输入目录
        output_dir: 输出目录

    Returns:
        copied_files: 复制的文件列表
    """
    # 需要复制的文件列表
    files_to_copy = ['cameras.txt', 'images.txt', 'frames.txt',
                     'rigs.txt', 'project.ini']

    copied_files = []

    for filename in files_to_copy:
        src = input_dir / filename
        if src.exists():
            dst = output_dir / filename
            shutil.copy2(src, dst)
            copied_files.append(filename)

    return copied_files


def save_statistics(output_dir, stats, filter_params, args):
    """
    保存统计信息到文本文件

    Args:
        output_dir: 输出目录
        stats: 过滤统计信息
        filter_params: 过滤参数（center, radius, etc.）
        args: 命令行参数
    """
    stats_file = output_dir / 'filter_statistics.txt'

    with open(stats_file, 'w', encoding='utf-8') as f:
        f.write("Point Cloud Filtering Statistics\n")
        f.write("=" * 60 + "\n")
        f.write(f"Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n")

        f.write(f"Input directory:  {args.input_dir}\n")
        f.write(f"Output directory: {output_dir}\n\n")

        f.write("Camera analysis:\n")
        f.write(f"  Total cameras: {filter_params['n_cameras']}\n")
        f.write(f"  Center position ({args.center_method}):\n")
        f.write(f"    X: {filter_params['center'][0]:.6f}\n")
        f.write(f"    Y: {filter_params['center'][1]:.6f}\n")
        f.write(f"    Z: {filter_params['center'][2]:.6f}\n")
        f.write(f"  Camera radius (mean): {filter_params['camera_radius']:.6f}\n")
        f.write(f"  Filter radius: {filter_params['filter_radius']:.6f} ({args.radius_scale*100:.1f}% scale)\n\n")

        f.write("Point cloud filtering:\n")
        total = stats['kept_points'] + stats['total_removed']
        f.write(f"  Original points: {total:,}\n")
        f.write(f"  Filtered points: {stats['kept_points']:,}\n")
        f.write(f"  Removed points:  {stats['total_removed']:,} ({stats['total_removed']/total*100:.1f}%)\n\n")

        if stats['removed_by_radius'] > 0:
            f.write(f"  Removed by radius:      {stats['removed_by_radius']:,}\n")
        if stats['removed_by_error'] > 0:
            f.write(f"  Removed by error:       {stats['removed_by_error']:,}\n")
        if stats['removed_by_track'] > 0:
            f.write(f"  Removed by track length: {stats['removed_by_track']:,}\n")

        f.write("\nFilter criteria:\n")
        f.write(f"  Distance from center: < {filter_params['filter_radius']:.6f}\n")
        if args.max_error:
            f.write(f"  Max reprojection error: < {args.max_error}\n")
        if args.min_track_length:
            f.write(f"  Min track length: >= {args.min_track_length}\n")

        f.write("\nFiles copied:\n")
        for filename in filter_params['copied_files']:
            f.write(f"  - {filename}\n")

        f.write("\nFiles processed:\n")
        f.write(f"  - points3D.txt (filtered)\n")

    return stats_file


def main():
    parser = argparse.ArgumentParser(
        description='基于相机位姿半径过滤COLMAP点云（支持自动读取建议参数）',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例用法:
  # 自动使用可视化脚本建议的参数（推荐）
  python filter_pointcloud_by_radius.py --input_dir ../sparse/0

  # 手动指定参数（覆盖自动建议）
  python filter_pointcloud_by_radius.py --input_dir ../sparse/0 --radius_scale 0.6

  # 添加额外过滤条件
  python filter_pointcloud_by_radius.py --input_dir ../sparse/0 --radius_scale 0.7 --max_error 2.0 --min_track_length 3

参数优先级: 手动指定 > 配置文件 > 默认值(0.7)
        """
    )

    parser.add_argument('--input_dir', type=str, required=True,
                        help='输入COLMAP重建结果文件夹（包含cameras.txt, images.txt, points3D.txt等）')
    parser.add_argument('--output_suffix', type=str, default='filtered',
                        help='输出文件夹前缀（默认：filtered）')
    parser.add_argument('--radius_scale', type=float, default=None,
                        help='半径缩放系数（0.0-1.0）。如不指定，将自动读取建议参数或使用默认值0.7')
    parser.add_argument('--center_method', type=str, default='median', choices=['mean', 'median'],
                        help='中心计算方法（默认：median，更鲁棒）')
    parser.add_argument('--max_error', type=float, default=None,
                        help='最大重投影误差（可选，用于额外过滤）')
    parser.add_argument('--min_track_length', type=int, default=None,
                        help='最小track length（可选，用于额外过滤）')

    args = parser.parse_args()

    # 确定radius_scale参数（三级优先级）
    script_dir = Path(__file__).parent
    config_path = script_dir / '.filter_config.json'
    config = load_config(config_path)

    param_source = None  # 参数来源
    suggestion_reason = None  # 建议原因

    if args.radius_scale is not None:
        # 优先级1：用户手动指定
        radius_scale = args.radius_scale
        param_source = "手动指定"
    elif config is not None:
        # 优先级2：从配置文件读取
        radius_scale = config.get('suggested_radius_scale', 0.7)
        param_source = "自动建议（来自可视化脚本）"
        suggestion_reason = config.get('suggestion_reason', '')
    else:
        # 优先级3：使用默认值
        radius_scale = 0.7
        param_source = "默认值"

    # 更新args（为了后续统一处理）
    args.radius_scale = radius_scale

    # 路径设置
    input_dir = Path(args.input_dir)
    input_dirname = input_dir.name
    output_dirname = f"{args.output_suffix}_{input_dirname}"
    output_dir = input_dir.parent / output_dirname

    # 检查输入文件
    required_files = ['images.txt', 'points3D.txt']
    for filename in required_files:
        if not (input_dir / filename).exists():
            print(f"❌ 错误：找不到必需文件 {input_dir / filename}")
            return

    # 创建输出目录
    output_dir.mkdir(parents=True, exist_ok=True)

    print("=" * 60)
    print("COLMAP点云半径过滤")
    print("=" * 60)
    print(f"\n📂 输入目录:  {input_dir}")
    print(f"📁 输出目录:  {output_dir}")

    # 显示参数来源
    print(f"\n🎚️  半径缩放参数:")
    print(f"   值: {radius_scale}")
    print(f"   来源: {param_source}")
    if suggestion_reason:
        print(f"   原因: {suggestion_reason}")
    if config:
        print(f"   相机半径: {config.get('camera_radius_mean', 'N/A'):.4f}")
        print(f"   过滤半径: {config.get('suggested_filter_radius', 'N/A'):.4f}")

    print(f"\n📍 中心方法:  {args.center_method}")

    # 步骤1：读取相机位置
    print(f"\n🔍 步骤1/4: 读取相机位姿...")
    images_txt = input_dir / 'images.txt'
    camera_positions = read_camera_positions(images_txt)
    print(f"   ✅ 读取了 {len(camera_positions)} 个相机位置")

    # 步骤2：计算过滤参数
    print(f"\n📐 步骤2/4: 计算过滤参数...")
    center, filter_radius, camera_radius = calculate_filter_parameters(
        camera_positions, args.radius_scale, args.center_method
    )
    print(f"   中心位置: ({center[0]:.4f}, {center[1]:.4f}, {center[2]:.4f})")
    print(f"   相机半径: {camera_radius:.4f}")
    print(f"   过滤半径: {filter_radius:.4f} ({args.radius_scale*100:.0f}%)")

    # 步骤3：过滤点云
    print(f"\n✂️  步骤3/4: 过滤点云...")
    input_points = input_dir / 'points3D.txt'
    output_points = output_dir / 'points3D.txt'
    stats = filter_points3d_file(
        input_points, output_points, center, filter_radius,
        args.max_error, args.min_track_length
    )

    total_original = stats['kept_points'] + stats['total_removed']
    print(f"   原始点数: {total_original:,}")
    print(f"   保留点数: {stats['kept_points']:,}")
    print(f"   删除点数: {stats['total_removed']:,} ({stats['total_removed']/total_original*100:.1f}%)")

    # 步骤4：复制其他文件
    print(f"\n📋 步骤4/4: 复制其他文件...")
    copied_files = copy_other_files(input_dir, output_dir)
    for filename in copied_files:
        print(f"   ✅ {filename}")

    # 保存统计信息
    filter_params = {
        'n_cameras': len(camera_positions),
        'center': center,
        'filter_radius': filter_radius,
        'camera_radius': camera_radius,
        'copied_files': copied_files
    }
    stats_file = save_statistics(output_dir, stats, filter_params, args)
    print(f"\n📊 统计信息已保存: {stats_file}")

    # 完成
    print("\n" + "=" * 60)
    print("✅ 过滤完成！")
    print("=" * 60)
    print(f"\n📁 输出文件夹: {output_dir}")
    print(f"\n💡 在COLMAP中查看结果:")
    print(f"   File → Import model → 选择文件夹:")
    print(f"   {output_dir.absolute()}")
    print()


if __name__ == '__main__':
    main()
