# COLMAP点云半径过滤工具

基于相机位姿自动计算过滤半径，清除COLMAP重建结果中的外围噪点。

## ✨ 新功能（v1.1）

- **🤖 自动参数传递**：可视化脚本会自动保存建议参数，过滤脚本可直接使用
- **📐 PCA主平面检测**：俯视图自动对齐到相机实际分布平面，显示正确的圆形
- **🧠 智能参数建议**：根据相机分布特征（紧密/分散）自动调整建议系数
- **🎚️ 三级参数优先级**：手动指定 > 自动建议 > 默认值

## 功能特点

- ✅ 自动从相机位姿计算合理的过滤半径（基于几何关系）
- ✅ 保留中心区域的点云，删除外围噪点
- ✅ 完整复制所有COLMAP文件，输出可直接导入COLMAP的结果
- ✅ 3D可视化相机分布（使用PCA自动检测主平面）
- ✅ 详细的统计报告和参数建议

## 文件说明

```
workspace/
├── visualize_camera_distribution.py  # 可视化相机分布，输出建议参数
├── filter_pointcloud_by_radius.py    # 核心过滤脚本
├── README.md                          # 本文档
└── requirements.txt                   # Python依赖
```

## 环境要求

推荐使用 `Kokoro_Pytorch` conda环境（已包含所需依赖）

```bash
conda activate Kokoro_Pytorch
```

或者在任何已安装以下库的环境中运行：
- numpy >= 1.20.0
- matplotlib >= 3.3.0
- scikit-learn >= 0.24.0

安装依赖：
```bash
conda install numpy matplotlib scikit-learn
```

## 快速开始（推荐工作流）

### 🚀 完全自动化流程（最简单）

```bash
conda activate Kokoro_Pytorch
cd E:\chicken_project\workspace

# 步骤1：运行可视化脚本
python visualize_camera_distribution.py --input_dir ..\sparse\0
# 会自动保存建议参数到 .filter_config.json

# 步骤2：运行过滤脚本（自动使用建议参数）
python filter_pointcloud_by_radius.py --input_dir ..\sparse\0
# 会自动读取 .filter_config.json 中的建议参数

# 步骤3：在COLMAP中查看结果
# File → Import model → 选择 E:\chicken_project\sparse\filtered_0
```

### 🎛️ 手动控制参数

如果你想自己指定参数（覆盖自动建议）：

```bash
# 手动指定 radius_scale
python filter_pointcloud_by_radius.py --input_dir ..\sparse\0 --radius_scale 0.6
```

**参数优先级**：
1. **手动指定** --radius_scale（最高优先级）
2. **自动建议** .filter_config.json（可视化脚本生成）
3. **默认值** 0.7（如果前两者都没有）

## 使用流程（详细）

### 步骤1：可视化相机分布

先运行可视化脚本，查看相机分布并获取建议的过滤参数。

```bash
python visualize_camera_distribution.py --input_dir ..\sparse\0
```

**✨ 新特性**：
- **PCA主平面检测**：俯视图会自动对齐到相机分布的主平面，显示为标准圆形
- **智能参数建议**：根据相机分布紧密度自动调整建议系数
- **自动保存配置**：建议参数保存到`.filter_config.json`

**输出示例**：
```
Camera Distribution Analysis Report
============================================================

📷 Total cameras: 212

📍 Center position (median):
   X: 0.123456
   Y: 0.456789
   Z: 0.789012

📏 Radius statistics:
   Mean:   1.234567
   Median: 1.198765
   Std:    0.156789
   Min:    0.987654
   Max:    1.567890

🎯 Suggested filter radius (based on mean radius):
   50% scale: 0.617284  (keeps 89.2% of cameras)
   60% scale: 0.740740  (keeps 94.8% of cameras)
   70% scale: 0.864197  (keeps 98.1% of cameras) ← RECOMMENDED
   80% scale: 0.987654  (keeps 99.5% of cameras)
   90% scale: 1.111111  (keeps 100.0% of cameras)

💡 Usage example:
   python filter_pointcloud_by_radius.py \
       --input_dir ../sparse/0 \
       --radius_scale 0.7
```

同时会弹出3D可视化窗口：
- 左图：3D相机分布和过滤半径球体
- 中图：距离分布直方图
- 右图：俯视图（XY平面）

### 步骤2：运行过滤脚本

根据步骤1的建议，运行过滤脚本。

**基础用法**（使用默认参数 radius_scale=0.7）：
```bash
python filter_pointcloud_by_radius.py --input_dir ..\sparse\0
```

**自定义半径缩放**：
```bash
python filter_pointcloud_by_radius.py --input_dir ..\sparse\0 --radius_scale 0.6
```

**添加额外过滤条件**：
```bash
python filter_pointcloud_by_radius.py \
    --input_dir ..\sparse\0 \
    --radius_scale 0.7 \
    --max_error 2.0 \
    --min_track_length 3
```

### 步骤3：在COLMAP中验证结果

```
1. 打开COLMAP GUI
2. File → Import model
3. 选择文件夹: E:\chicken_project\sparse\filtered_0
4. 查看过滤后的点云效果
```

### 步骤4：调整参数（如果需要）

如果效果不满意，调整 `radius_scale` 参数重新运行：

- **太松（保留了太多噪点）** → 降低 radius_scale（如 0.6）
- **太紧（删除了有用的点）** → 提高 radius_scale（如 0.8）

重新运行会自动覆盖输出文件夹（或使用不同的 `--output_suffix`）。

## 参数说明

### visualize_camera_distribution.py

| 参数 | 说明 | 默认值 |
|------|------|--------|
| `--input_dir` | COLMAP重建结果文件夹（包含images.txt） | 必需 |

### filter_pointcloud_by_radius.py

| 参数 | 说明 | 默认值 |
|------|------|--------|
| `--input_dir` | 输入COLMAP重建结果文件夹 | 必需 |
| `--output_suffix` | 输出文件夹前缀 | `filtered` |
| `--radius_scale` | 半径缩放系数（0.0-1.0） | `0.7` |
| `--center_method` | 中心计算方法（mean/median） | `median` |
| `--max_error` | 最大重投影误差（可选） | 无 |
| `--min_track_length` | 最小track length（可选） | 无 |

**参数详解**：

**radius_scale**：
- 越小越严格，删除越多
- 推荐范围：0.5-0.9
- 默认 0.7 是平衡点

**center_method**：
- `median`：中位数，更鲁棒，不受极端值影响（推荐）
- `mean`：平均值，如果相机分布很均匀可以用

**max_error**：
- 额外过滤条件：删除重投影误差大的点
- 单位：像素
- 推荐值：1.0-3.0

**min_track_length**：
- 额外过滤条件：删除被观察次数少的点
- 被越多相机看到的点越可靠
- 推荐值：3-5

## 输出说明

### 文件结构

```
E:\chicken_project\
└── sparse\
    ├── 0\                        # 原始重建结果
    │   ├── cameras.txt
    │   ├── frames.txt
    │   ├── images.txt
    │   ├── points3D.txt
    │   ├── project.ini
    │   └── rigs.txt
    └── filtered_0\               # 过滤后的结果
        ├── cameras.txt           # 复制自0\
        ├── frames.txt            # 复制自0\
        ├── images.txt            # 复制自0\
        ├── points3D.txt          # 过滤后的点云
        ├── project.ini           # 复制自0\
        ├── rigs.txt              # 复制自0\
        └── filter_statistics.txt # 统计信息（新生成）
```

### filter_statistics.txt 示例

```
Point Cloud Filtering Statistics
============================================================
Date: 2025-11-13 15:30:45

Input directory:  E:\chicken_project\sparse\0
Output directory: E:\chicken_project\sparse\filtered_0

Camera analysis:
  Total cameras: 212
  Center position (median):
    X: 0.123456
    Y: 0.456789
    Z: 0.789012
  Camera radius (mean): 1.234567
  Filter radius: 0.864197 (70.0% scale)

Point cloud filtering:
  Original points: 45,678
  Filtered points: 32,145
  Removed points:  13,533 (29.6%)

  Removed by radius: 13,533

Filter criteria:
  Distance from center: < 0.864197

Files copied:
  - cameras.txt
  - frames.txt
  - images.txt
  - project.ini
  - rigs.txt

Files processed:
  - points3D.txt (filtered)
```

## 工作原理

### 1. 相机位姿提取

从 `images.txt` 读取每张照片的旋转四元数 (qw, qx, qy, qz) 和平移向量 (tx, ty, tz)，计算相机中心位置：

```
C = -R^T * t
```

其中 R 是由四元数转换的旋转矩阵。

### 2. 中心和半径计算

- **中心**：所有相机位置的中位数（median，更鲁棒）
- **相机半径**：相机到中心距离的平均值
- **过滤半径**：相机半径 × radius_scale

### 3. 点云过滤

对 `points3D.txt` 中的每个点：
```
distance = ||point_position - center||
if distance <= filter_radius:
    keep point
else:
    remove point
```

### 4. 文件输出

- `points3D.txt`：只保留通过过滤的点
- 其他文件：直接复制，保持完整性
- `filter_statistics.txt`：统计信息

## 常见问题

### Q1: 为什么过滤后点云还是有噪点？

**可能原因**：
- `radius_scale` 太大，降低到 0.5-0.6 试试
- 噪点在半径内，考虑使用 `--max_error` 额外过滤

### Q2: 为什么过滤后把肉鸡的部分也删掉了？

**可能原因**：
- `radius_scale` 太小，提高到 0.8-0.9
- 先用可视化脚本查看相机分布，确认肉鸡确实在中心

### Q3: images.txt 中引用了被删除的点怎么办？

**不用担心**：COLMAP会自动忽略不存在的点ID，这是正常的。

### Q4: 可以批量处理多个重建结果吗？

**可以**：写个简单的脚本循环调用：
```bash
for dir in sparse/0 sparse/1 sparse/2; do
    python filter_pointcloud_by_radius.py --input_dir $dir
done
```

### Q5: 过滤后能用于NeRF/3DGS吗？

**可以**：过滤后的结果是标准的COLMAP格式，可以直接用于：
- BARF（NeRF with Bundle Adjustment）
- Deblurring 3DGS
- 其他基于COLMAP的方法

## 技术细节

### COLMAP文件格式说明

**cameras.txt**：相机内参（焦距、畸变等）
- 不包含位置信息
- 过滤时直接复制

**images.txt**：每张照片的位姿（位置+朝向）
- 包含旋转四元数和平移向量
- 用于计算相机位置分布
- 过滤时直接复制（不修改位姿）

**points3D.txt**：3D点云
- 每个点包含：位置、颜色、误差、track信息
- 这是过滤的主要对象

**其他文件**：frames.txt, rigs.txt, project.ini
- 项目配置文件
- 过滤时直接复制

### 为什么用 median 而不是 mean？

**median（中位数）更鲁棒**：
- 不受极端值影响
- 如果有几个相机位置异常，不会偏移中心
- 对于环状分布，median 和 mean 接近，但 median 更安全

### 数学原理

**相机中心计算**：
```
世界坐标系中的相机位置 C = -R^T * t
```

**距离计算**（欧氏距离）：
```
d = sqrt((x - cx)^2 + (y - cy)^2 + (z - cz)^2)
```

## 致谢

本工具基于COLMAP重建结果，用于辅助处理模糊图像重建中的噪点问题。

适用于以下研究方向：
- 模糊图像3D重建
- NeRF位姿优化（BARF）
- 3D Gaussian Splatting (3DGS)

## 作者

Claude Code

## 版本历史

- v1.0 (2025-11-13)
  - 初始版本
  - 支持半径过滤
  - 支持可视化预览
  - 支持额外过滤条件（error, track length）
