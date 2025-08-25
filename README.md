# apriltag-pybind11

基于官方 `apriltag` C 库的 Python 扩展，使用 **pybind11** 实现，并补充了姿态估计 (`estimate_tag_pose`) 功能。相比 upstream 自带的 C API 封装：

- 使用现代 C++/pybind11，兼容多 Python 版本
- `Detector.detect()` 返回含角点、中心、单应矩阵的 `Detection` 对象
- `Detection.pose(tagsize, fx, fy, cx, cy)` 直接计算位姿，返回 `PoseResult(error, R(3x3), t(3))`
- 自动获取 homography 并在 Python 侧暴露姿态矩阵

## 目录结构
```
CMakeLists.txt              # 顶层，拉取 pybind11 并构建扩展
apriltag/                   # upstream apriltag 源码 (作为子目录)
python_binding/pybind11_module.cpp  # 绑定实现
README.md
```

## 依赖
- CMake >= 3.16
- Python (含 Development / headers, 以及 NumPy)
- C/C++ 编译器 (支持至少 C++14)
- (可选) 已安装的 pybind11；若未找到会自动通过 FetchContent 下载


## 配置与编译
在项目根目录执行：
```bash
mkdir -p build
cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
cmake --build . -j
```
成功后将生成 Python 扩展模块 (例如 `apriltag.cpython-<ver>-<arch>.so`) 位于 `build/` 中。

最简单的安装方式是将该文件直接复制到当前 python 环境的 site-packages 下面。

```bash
python3 -c "import sysconfig; print(sysconfig.get_paths()['platlib'])"
```

<!-- ## 安装
```bash
cd build
cmake --install .
```
安装路径默认遵循 `Python3_SITEARCH` (即 site-packages)。若想自定义：
```bash
cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/your/prefix ..
cmake --build . -j
cmake --install .
```
或者直接复制生成的 `.so` 到你想要的包目录（例如虚拟环境的 `site-packages/`）。 -->

## 使用示例
```python
import cv2  # 仅示例读取灰度图，可用任意方式获得 uint8 灰度图
import numpy as np
import apriltag

# 创建检测器 (family 可选：tag36h11, tag25h9, tag16h5 等)
detector = apriltag.Detector("tag36h11", threads=4, maxhamming=1, decimate=2.0, blur=0.0, refine_edges=True, debug=False)

img = cv2.imread("example.png", cv2.IMREAD_GRAYSCALE)  # shape: (H, W), dtype uint8

detections = detector.detect(img)
print("Found", len(detections), "tags")

# 假设已知相机内参 & tag 物理尺寸 (米)
fx, fy = 600.0, 600.0
cx, cy = img.shape[1] / 2.0, img.shape[0] / 2.0
tagsize = 0.162  # 例如 16.2 cm

for det in detections:
    pose = det.pose(tagsize, fx, fy, cx, cy)
    R = pose.R  # numpy 3x3
    t = pose.t  # numpy 3
    print(f"id={det.id} err={pose.error:.4f} t={t.ravel()}\nR=\n{R}")
```

## API 概要
- `Detector(family, threads=1, maxhamming=1, decimate=2.0, blur=0.0, refine_edges=True, debug=False)`
- `Detector.detect(image: np.ndarray[uint8, HxW]) -> List[Detection]`
- `Detection` 属性：`id`, `hamming`, `decision_margin`, `center (2,)`, `corners (4,2)`
- `Detection.pose(tagsize, fx, fy, cx, cy) -> PoseResult`
- `PoseResult`：`error`, `R (3x3 numpy)`, `t (3,) numpy`

## 常见问题
1. 找不到 Python 头文件：请确认安装了 `python3-dev` (或等价包)。
2. 检测结果为空：检查图像是否为单通道 uint8；尝试降低 `decimate` 或增加 `blur`。
3. 姿态发散或误差大：确保相机内参正确且 `tagsize` 单位为米。

