# 从深度图计算点云：原理推导与 RobotView 实现说明

> 文档版本：2026-06-25  
> 对应代码：`RobotCameraCalibration` → `RobotDepthPointCloudBuilder`  
> 应用场景：YOLO 分割面板 — 彩色/灰度图特征与深度图像素对齐，反投影为彩色点云并在三维视口显示

---

## 1. 问题定义

给定：

- 一幅与彩色相机**对齐（registered）**的深度图 \(D(u,v)\)，每个像素存储该视线方向上的深度信息；
- 相机内参 \(f_x, f_y, c_x, c_y\)（径向/切向畸变 \(k_1,k_2,p_1,p_2\) 当前反投影模块**未使用**）；
- （可选）YOLO 分割得到的特征掩膜 \(M(u,v)\in\{0,255\}\)。

目标：对深度图中每个**有效**像素 \((u,v)\)，计算其在**相机坐标系**下的三维点 \(\mathbf{P}_c=(X,Y,Z)^\top\)（单位：米），组成点云；特征像素标红，其余有效点标绿。

RobotView 数据流：

```
彩色/灰度图 ──► YOLO 推理 ──► 特征掩膜 M(u,v)
                                    │
深度图 D(u,v) ──────────────────────┼──► 反投影 ──► RobotPointCloudModel ──► OSG 三维显示
                                    │
相机内参 (fx,fy,cx,cy) + depthScale ─┘
```

---

## 2. 坐标系约定

采用**计算机视觉常用约定**（OpenCV / RealSense / Kinect 等）：

| 符号 | 含义 |
|------|------|
| 相机坐标系 \(O_c\) | 光心为原点；\(Z_c\) 沿光轴指向场景（**深度方向**）；\(X_c\) 向右；\(Y_c\) 向下 |
| 图像坐标 | 列 \(u\)（`col`）向右，行 \(v\)（`row`）向下；左上角为 \((0,0)\) |
| 深度 \(Z\) | 空间点沿光轴到光心的距离（**米**），**不是**斜距 \(|\mathbf{P}_c|\) |

**与代码的对应**：OpenCV 矩阵行优先，`row` ↔ \(v\)，`col` ↔ \(u\)。

> 注：部分 CAD / 机器人工具使用 \(Y\) 向上；本模块输出点云在相机系，OSG 视口可整体变换。

---

## 3. 针孔相机模型：正投影（3D → 2D）

### 3.1 相似三角形推导

相机光心、空间点 \(\mathbf{P}_c=(X,Y,Z)\) 与其像点 \((u,v)\) 构成相似三角形：

\[
\frac{X}{Z} = \frac{u - c_x}{f_x}, \qquad
\frac{Y}{Z} = \frac{v - c_y}{f_y}
\]

定义**归一化像平面坐标**（无量纲）：

\[
x_n = \frac{X}{Z}, \quad y_n = \frac{Y}{Z}
\]

则像素坐标：

\[
u = f_x\, x_n + c_x, \qquad v = f_y\, y_n + c_y
\]

### 3.2 齐次矩阵形式

\[
Z \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}
=
\underbrace{\begin{bmatrix}
f_x & 0 & c_x \\
0 & f_y & c_y \\
0 & 0 & 1
\end{bmatrix}}_{\mathbf{K}}
\begin{bmatrix} X \\ Y \\ Z \end{bmatrix}
= \mathbf{K}\,\mathbf{P}_c
\]

`RobotCameraIntrinsics` 中 `fx, fy, cx, cy` 即 \(\mathbf{K}\) 的四个独立参数；`RobotCameraModel::project` 在标定流程中实现正投影（含畸变时先畸变再乘 \(\mathbf{K}\)）。

---

## 4. 反投影：深度图 → 三维点（核心推导）

### 4.1 已知量与未知量

对每个像素 \((u,v)\)：

- **已知**：内参 \(f_x,f_y,c_x,c_y\)，深度图原始值 \(\text{raw}=D(u,v)\)，缩放系数 \(s\)（`depthScale`）；
- **求**：\(\mathbf{P}_c=(X,Y,Z)^\top\)。

物理深度（米）：

\[
\boxed{Z = \text{raw}(u,v) \cdot s}
\]

其中 \(s\) 的单位为 **米/原始值**（见第 5 节）。

### 4.2 由正投影式代数反解

由 \(u = f_x \dfrac{X}{Z} + c_x\) 得：

\[
X = (u - c_x)\,\frac{Z}{f_x}
\]

由 \(v = f_y \dfrac{Y}{Z} + c_y\) 得：

\[
Y = (v - c_y)\,\frac{Z}{f_y}
\]

**最终反投影公式（本软件实现）**：

\[
\boxed{
\begin{aligned}
X &= (u - c_x)\,\dfrac{Z}{f_x} \\[4pt]
Y &= (v - c_y)\,\dfrac{Z}{f_y} \\[4pt]
Z &= \text{raw}(u,v) \cdot s
\end{aligned}
}
\]

代码（`RobotDepthPointCloudBuilder::buildPointCloudInternal`）：

```cpp
const double depthMeters = rawDepth * depthScale;
const double x = (col - intrinsics.cx) * depthMeters / intrinsics.fx;
const double y = (row - intrinsics.cy) * depthMeters / intrinsics.fy;
const double z = depthMeters;
```

### 4.3 矩阵形式

记 \(\tilde{\mathbf{p}}=(u,v,1)^\top\)，则：

\[
\mathbf{P}_c = Z\,\mathbf{K}^{-1}\,\tilde{\mathbf{p}}
\]

\[
\mathbf{K}^{-1} =
\begin{bmatrix}
1/f_x & 0 & -c_x/f_x \\
0 & 1/f_y & -c_y/f_y \\
0 & 0 & 1
\end{bmatrix}
\]

展开：

\[
\begin{bmatrix} X \\ Y \\ Z \end{bmatrix}
=
Z
\begin{bmatrix}
(u-c_x)/f_x \\
(v-c_y)/f_y \\
1
\end{bmatrix}
\]

与上式完全一致。这是 OpenNI、RealSense SDK、PCL `createPointCloud` 的标准做法。

### 4.4 几何意义

固定 \(Z\) 时，相邻像素在空间中对应的物理间距约为：

\[
\Delta X \approx \frac{Z}{f_x}\,\Delta u, \qquad
\Delta Y \approx \frac{Z}{f_y}\,\Delta v
\]

因此：

- 焦距 \(f_x,f_y\) 越大，同样像素位移对应更小物理位移（视场更窄）；
- 深度 \(Z\) 越大，同样像素对应更大物理位移（点云更“稀疏”）；
- \(c_x,c_y\) 决定光轴穿过的像素位置，影响点云在 \(X,Y\) 方向的偏移。

### 4.5 深度来源的无关性

深度图可来自结构光、ToF、双目视差或激光扫描。**反投影阶段不再区分来源**，只要：

1. \(Z\) 与 \((u,v)\) 在同一像素网格；
2. \(Z\) 的物理含义为**沿光轴距离**（非斜距）；
3. 内参 \(f_x,f_y,c_x,c_y\) 与拍摄该深度图时的相机一致。

---

## 5. 深度原始值 raw 与 depthScale

### 5.1 核心关系

深度文件存的是**原始整数或浮点**，不是米：

\[
\boxed{Z_{\text{m}} = \text{raw}(u,v) \times s}
\]

| 量 | 含义 | 界面 |
|----|------|------|
| `raw` | 像素存储值，无单位 | 识别结果中「raw 范围 / 中位数」 |
| \(s\) | 米与 raw 的比例 | **深度缩放 (米/原始值)** |
| \(Z\) | 物理深度（米） | 反投影直接使用 |

**常见错误**：把 raw 的中位数（如 1500）误填为 `depthScale`。  
正确：16 位毫米深度 raw=1500 时，应设 \(s=0.001\)，得 \(Z=1.5\,\text{m}\)。

### 5.2 常见格式与推荐 scale

| 格式 | OpenCV 类型 | 典型 raw | 推荐 \(s\) | 说明 |
|------|-------------|----------|------------|------|
| 16 位 PNG/TIF（RealSense 等） | `CV_16UC1` | 500～5000（毫米） | `0.001` | \(Z=\text{raw}/1000\) |
| 32 位 float（米） | `CV_32FC1` | 0.3～10 | `1.0` | raw 已是米 |
| 32 位 float（毫米） | `CV_32FC1` | 300～10000 | `0.001` | 需看设备文档 |
| 8 位灰度 / JPEG | `CV_8UC1` | 0～255 | **按设备** | 常为可视化或压缩深度，精度低 |
| 厘米编码 | 整型 | 50～500 | `0.01` | \(Z=\text{raw}/100\) |

代码 `readRawDepth` 支持 `CV_8UC1`、`CV_16UC1`、`CV_32FC1`：

\[
Z_{\text{m}} = \operatorname{cast}(\text{raw}) \times s
\]

### 5.3 无效 raw 判定

实现（`isInvalidRawDepth`）跳过：

| 条件 | 原因 |
|------|------|
| `raw ≤ 0` | 无深度 / 遮挡 |
| `NaN` / `Inf` | float 异常 |
| `raw ≥ 65535`（16 位） | 常见无效标记（Kinect / RealSense） |

### 5.4 有效深度范围过滤

换算为米后，默认还过滤：

\[
Z \notin [Z_{\min}, Z_{\max}]
\]

默认 \(Z_{\min}=0.01\,\text{m}\)，\(Z_{\max}=10\,\text{m}\)（`Options::minDepthMeters` / `maxDepthMeters`）。

启用 `autoAdjustDepthUnit` 时，会根据深度图统计**自适应** \(Z_{\min}, Z_{\max}\)（见 5.6）。

### 5.5 深度图加载（多格式）

`loadDepthImage` 行为摘要：

| 输入 | 处理 |
|------|------|
| 16 位 RGB PNG | 取首通道为深度 |
| 8 位 / JPEG 多通道 | 转灰度作为深度（JPEG 有损，精度有限） |
| 单通道 16/8/float | 直接使用 |
| 其他类型 | 转为 `CV_32FC1` |

支持扩展名：`.png` `.jpg` `.jpeg` `.tif` `.tiff` `.exr` `.bmp` 等。

选择深度图后，`analyzeDepthImageFile` 输出格式、raw 统计、推测单位与建议 `depthScale`（`RobotDepthImageInfo`）。

### 5.6 自动校正 depthScale（`autoAdjustDepthUnit`）

当用户设置的 \(s\) 导致**零有效点**时，自动尝试：

**Step 1 — 候选 scale**

- 整型深度：\(\{s_{\text{user}}, 0.001, 0.01, 1.0, 0.0001\}\)
- float 深度：\(\{s_{\text{user}}, 1.0, 0.001, 0.01\}\)

**Step 2 — 评分**

对每个候选 \(s_c\)，在搜索范围 \(Z\in[0.001, 200]\,\text{m}\) 内统计有效像素数，取**有效点最多**的 \(s_c\)。

**Step 3 — 自适应深度范围**

对选定 \(s\)，收集所有 \(\text{raw}\cdot s\)，取 1% / 99% 分位并留 20% 余量，得到 \([Z_{\min}, Z_{\max}]\)（上限封顶 500 m）。

**Step 4 — 重试反投影**

用校正后的 \(s\) 与范围再次构建点云；成功则写回 UI 的「深度缩放」。

---

## 6. 彩色图与深度图的像素对应

YOLO 在**彩色/灰度图**上推理得掩膜 \(M(u,v)\)；反投影在**深度图**上逐像素进行。

**前提**：

\[
W_{\text{color}} = W_{\text{depth}}, \quad H_{\text{color}} = H_{\text{depth}}
\]

且 RGB-D 已对齐，同一 \((u,v)\) 表示同一条视线：

\[
M_{\text{color}}(u,v) \equiv M_{\text{depth}}(u,v)
\]

尺寸不一致时本软件**报错**，不自动缩放深度图。

对齐方式（硬件/标定层，非本模块实现）：

1. **硬件对齐**：深度图出厂对齐到彩色流；
2. **软件对齐**：已知 \(\mathbf{T}_{c\leftarrow d}\) 与各自内参，重投影 depth 到 color 平面；
3. **同传感器**：color/depth 共用光心与分辨率。

彩色图加载（`RobotColorImageLoader`）：灰度自动转 BGR，RGBA 丢弃 Alpha，供 YOLO 三通道输入。

---

## 7. YOLO 特征掩膜与点云着色

### 7.1 掩膜合并

每个检测实例 \(M_i(u,v)\) 做并集：

\[
M(u,v) = \bigvee_i \big(M_i(u,v) > 0\big)
\]

实现：`cv::bitwise_or` 合并 `RobotYoloSegDetection::mask`（`buildFeatureMask`）。

用户可在「查看检测结果」对话框中删除/复原特征；删除后掩膜与点云同步更新。

### 7.2 着色规则

\[
\text{color}(u,v) =
\begin{cases}
(255,0,0) & M(u,v) > 0 \quad\text{（特征，红）} \\
(0,255,0) & \text{否则} \quad\text{（背景，绿）}
\end{cases}
\]

存储：`RobotColoredPointCloud::positions`（`float` 连续 \(x,y,z\)），`colors`（`uint8` RGB）。

---

## 8. 完整算法（与代码对应）

**输入**：深度图 \(D\)，内参 \(\mathbf{K}\)，掩膜 \(M\)，选项  
\(\{s, Z_{\min}, Z_{\max}, \text{stride}, \text{autoAdjust}\}\)。

**输出**：点云 \(\mathcal{P}=\{(\mathbf{P}_i, \mathbf{c}_i)\}\)。

```
算法 DepthToColoredPointCloud(D, K, M, options):
    若 D 无有效 raw：报错退出

    cloud ← BuildPointCloud(D, K, M, s, Z_min, Z_max, stride)

    若 cloud 为空 且 autoAdjust:
        s ← ChooseDepthScale(D, s)           // 最大化有效点数
        (Z_min, Z_max) ← ChooseDepthRange(D, s)
        cloud ← BuildPointCloud(...)

    若 cloud 仍为空：输出 raw 统计与诊断信息，报错
    返回 cloud

函数 BuildPointCloud 内层循环:
    for v ← 0 to rows-1 step stride:
        for u ← 0 to cols-1 step stride:
            raw ← D(v,u)
            if raw 无效: continue
            Z ← raw * s
            if Z ∉ [Z_min, Z_max]: continue
            X ← (u - cx) * Z / fx
            Y ← (v - cy) * Z / fy
            加入 (X,Y,Z)；按 M(v,u) 着红/绿
```

`pixelStride = 1` 为全分辨率稠密点云；`stride > 1` 可降采样（当前 UI 默认 1）。

---

## 9. 畸变与未建模项

### 9.1 镜头畸变

完整流程应对 \((u,v)\) 做去畸变得 \((x_n,y_n)\)，再：

\[
X = x_n Z,\quad Y = y_n Z
\]

当前 `RobotDepthPointCloudBuilder` **未使用** `k1,k2,p1,p2`。畸变较大时边缘误差明显。改进：OpenCV `cv::undistortPoints`。

### 9.2 深度噪声与飞点

- 反光、透明、边缘 → raw=0 或跳变 → 被丢弃；
- 飞点（flying pixels）当前未做中值/统计滤波。

### 9.3 外参与世界坐标

本模块输出**相机坐标系**点云。变换到机器人基座：

\[
\mathbf{P}_{\text{base}} = \mathbf{T}_{\text{base}\leftarrow c}\,\mathbf{P}_c
\]

\(\mathbf{T}\) 来自手眼标定。YOLO 点云默认在相机系下显示。

---

## 10. 数值示例

### 10.1 标准 16 位毫米深度

内参：\(f_x=f_y=800\,\text{px}\)，\(c_x=320\)，\(c_y=240\)。  
像素 \((u,v)=(420,340)\)，raw = 1500，`depthScale` \(s=0.001\)：

\[
Z = 1500 \times 0.001 = 1.5\,\text{m}
\]

\[
X = (420-320)\times\frac{1.5}{800} = 0.1875\,\text{m},\quad
Y = (340-240)\times\frac{1.5}{800} = 0.1875\,\text{m}
\]

\[
\mathbf{P}_c \approx (0.188,\ 0.188,\ 1.5)^\top\,\text{m}
\]

**互验**（附录 B）：\(\hat u = 800\times0.1875/1.5+320=420\)，\(\hat v=340\)。✓

### 10.2 错误 scale 导致点云为空

raw 中位数 = 1500（毫米），误设 \(s=1000\)：

\[
Z = 1500 \times 1000 = 1.5\times10^6\,\text{m}
\]

远超 \(Z_{\max}=10\,\text{m}\)，**全部像素被过滤** → 报错「未生成有效点云」。  
修正：\(s=0.001\)。

### 10.3 32 位 float 米制

raw = 1.5，`depthScale` \(s=1.0\)：

\[
Z=1.5\,\text{m},\quad
X=(420-320)\times1.5/800=0.1875\,\text{m}
\]

若误设 \(s=0.001\)，则 \(Z=0.0015\,\text{m}\)，低于 \(Z_{\min}=0.01\,\text{m}\)，同样被过滤。

---

## 11. 点云规模估计

分辨率 \(W\times H\)，stride = 1，有效点比例 \(\eta\)：

\[
N_{\text{points}} \approx \eta \cdot W \cdot H
\]

例：1280×720，\(\eta=0.8\) → 约 737k 点；每点约 15 B（3×float + 3×uint8）→ 约 11 MB（不含 OSG 开销）。

---

## 12. 软件模块索引

| 模块 | 路径 | 职责 |
|------|------|------|
| `RobotDepthPointCloudBuilder` | `RobotCameraCalibration/inc/vision/` | 读深度图、格式分析、反投影、着色 |
| `RobotColorImageLoader` | 同上 | 彩色/灰度图加载，转 BGR |
| `RobotCameraIntrinsics` | `RobotCameraModel.h` | \(f_x,f_y,c_x,c_y\) |
| `RobotColoredPointCloud` | `RobotBackend/inc/core/` | 顶点 + RGB |
| `RobotPointCloudModel` | `RobotBackend/inc/model/` | 点云业务对象 |
| `RobotHandEyeModule::buildAndEmitYoloPointCloud` | `RobotHandEyeCalibration` | 推理后构建并发射点云 |
| `RobotModelViewerModule::displayPointCloudModel` | `RobotModelViewer` | OSG 显示 |

---

## 13. 使用检查清单

1. 彩色图与深度图**同宽高**；
2. 查看选择深度图后的**格式说明**，确认 `depthScale` 与 raw 单位一致；
3. 16 位毫米 → `0.001`；32 位 float 米 → `1.0`；**勿把 raw 中位数当 scale**；
4. 内参 \(f_x,f_y,c_x,c_y\) 与拍摄该 RGB-D 时一致（YOLO 面板「深度反投影」区，与手眼标定独立）；
5. 优先使用 **16 位 PNG/TIF** 原始深度，避免 JPEG 可视化图；
6. 推理完成后可「查看检测结果」编辑特征，点云与预览同步更新。

---

## 14. 常见问题诊断

| 现象 | 可能原因 | 处理 |
|------|----------|------|
| 未生成有效点云 | `depthScale` 错误 | 看 raw 中位数；16 位毫米用 0.001 |
| 有效采样很低（如 13%） | 大量 0 / 65535 | 检查是否伪彩图或非深度文件 |
| 8 位 + 多通道转灰度 | JPEG/可视化深度 | 换 16 位原始深度 |
| 点云形状对但尺度错 | scale 差 10³ 倍 | 在 0.001 / 1.0 间调整 |
| 点云与 RGB 错位 | 未对齐或分辨率不同 | 使用设备对齐深度流 |
| 边缘发散 | 未去畸变 | 后续可接入 `undistortPoints` |

---

## 15. 参考文献

1. Hartley & Zisserman, *Multiple View Geometry in Computer Vision*  
2. OpenCV `calib3d` — `projectPoints` / `undistortPoints`  
3. RealSense / Azure Kinect — depth units & depth-to-color alignment  
4. YOLOv8 Segment — 实例掩膜与检测框坐标系  

---

## 附录 A：符号表

| 符号 | 含义 |
|------|------|
| \(u,v\) | 像素列、行（`col`, `row`） |
| \(X,Y,Z\) | 相机系坐标（米） |
| \(f_x,f_y\) | 焦距（像素） |
| \(c_x,c_y\) | 主点（像素） |
| raw | 深度图原始像素值（**不是米**） |
| \(s\) | `depthScale`（米/raw） |
| \(D(u,v)\) | 深度图 |
| \(M(u,v)\) | 特征掩膜 |

---

## 附录 B：正投影互验

对反投影结果 \((X,Y,Z)\)：

\[
\hat u = f_x \frac{X}{Z} + c_x,\quad
\hat v = f_y \frac{Y}{Z} + c_y
\]

应满足 \(\hat u \approx u,\ \hat v \approx v\)（浮点误差内）。可用于单元测试。

---

## 附录 C：raw 与 depthScale 速查

```
物理深度(米) = raw × depthScale

例：raw=2288, s=0.001  →  Z=2.288 m
例：raw=1.5,   s=1.0    →  Z=1.5 m
例：raw=100,   s=0.01   →  Z=1.0 m  (raw 为厘米)
```

界面「raw 中位 100」表示一半有效像素原始值约为 100，**不是**让你填 `depthScale=100`。

---

*本文档描述与 `RobotDepthPointCloudBuilder` 当前实现一致；算法变更时请同步更新。*
