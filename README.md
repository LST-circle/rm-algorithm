# 机甲杯视觉算法

中间考核 · 视觉方向

## 任务对照

| 编号 | 任务 | 实现方式 | 对应文件 |
|---|---|---|---|
| **任务 1** | 识别能量机关「待激活 / 已激活」灯效，并在图像中标注 | HSV 颜色阈值 + 轮廓筛选 + 长宽比/填充度过滤 + 画圈标注 | `rune_detector.py` |
| **任务 2** | 调用相机并实时显示画面 | `cv2.VideoCapture` 取流 + `cv2.imshow` 逐帧显示 | 两个脚本都包含 |
| **任务 3** | 解算靶的位姿，计算枪管所需转角 | 四边形检测 + `cv2.solvePnP` + `yaw/pitch` | `task3_pnp.py` |
| 任务 4 | 仿真环境逐阶段击打 | 在仿真平台完成，代码不在本仓库 | — |

## 目录

```
rm-algorithm/
├─ rune_detector.py        任务 1：ROS2 灯效识别节点
├─ task3_pnp.py            任务 3：位姿解算与转角计算
├─ 技术文档.docx            任务 1 的技术方案说明
├─ requirements.txt        任务 3 的 Python 依赖
└─ README.md
```

## 任务 1：灯效识别（`rune_detector.py`）

ROS2 节点，订阅相机图像，识别能量机关灯条，发布目标像素坐标。

**数据流**

```
/camera/image_raw  →  HSV 阈值  →  轮廓筛选  →  /rune_target_pixels (Point)
                                            └→  画面画圈标注
```

**筛选条件**

| 参数 | 作用 | 默认 |
|---|---|---|
| HSV `lower_blue` / `upper_blue` | 蓝色灯条范围 | `[100,150,150]` ~ `[140,255,255]` |
| 轮廓面积 | 过滤噪点和小亮点 | 100 ~ 5000 像素 |
| 长宽比 | 灯条是细长的 | 1.0 ~ 2.5 |
| 最小外接矩形长边 | 限制目标大小 | < 100 像素 |
| 填充度 `extent` | 区分灯条与实心块 | 0.2 ~ 0.7 |

**话题**

| 方向 | 话题 | 类型 |
|---|---|---|
| 订阅 | `/camera/image_raw` | `sensor_msgs/Image` |
| 发布 | `/rune_target_pixels` | `geometry_msgs/Point`（x, y 为像素坐标） |

**运行**（需要 ROS2 环境）

```bash
pip install opencv-python numpy
# 先启动相机驱动，使 /camera/image_raw 有数据
python3 rune_detector.py
```

## 任务 2：相机调用与实时显示

两个脚本都实现了以下流程：

```python
cap = cv2.VideoCapture(index)      # 打开相机
ok, frame = cap.read()             # 读一帧
cv2.imshow("window", frame)        # 实时显示
cv2.waitKey(1)                     # 刷新窗口
```

- `task3_pnp.py` 在画面上叠加绿色四边形和角度数字；
- `rune_detector.py` 在画面上叠加目标圆和像素坐标。

**这就是任务 2「调用相机并实时显示」的实现与证据。**

## 任务 3：位姿解算（`task3_pnp.py`）

1. 读画面上灰度、二值化；
2. 找轮廓，逼近四边形（认为是靶面方块）；
3. `cv2.solvePnP` 解算位姿；
4. 由平移向量算 `yaw` / `pitch`，即云台需要转的角度；
5. 画面画出四边形并显示角度。

**运行**

```bash
pip install -r requirements.txt
python task3_pnp.py
```

按 `q` 退出。

**运行前必须改三处**

| 位置 | 改成什么 |
|---|---|
| `CAMERA_INDEX` | 相机的索引，0/1/2 依次试 |
| `TARGET_SIZE_MM` | 靶面方块的真实边长（毫米） |
| `camera_matrix` / `dist_coeffs` | 用棋盘格标定出来的值 |

> 内参不准确，角度就是错的，标定是必须做的。

**输出示例**

```
解算成功 -> Yaw  12.35 度  Pitch  -3.42 度  距离 1.28 米
```

## 依赖

| 文件 | 依赖 |
|---|---|
| `task3_pnp.py` | `opencv-python`、`numpy`（见 `requirements.txt`） |
| `rune_detector.py` | ROS2（`rclpy`、`sensor_msgs`、`geometry_msgs`、`cv_bridge`）、`opencv-python`、`numpy` |

## 已知限制

- **任务 1**：只针对蓝色灯条，换灯色要改 HSV 阈值；没有做时序滤波，坐标会跳；
- **任务 3**：四角顺序未排序，靶子旋转角度大时对应关系会错；内参是近似值，需标定；没有跟踪滤波，角度会抖；
- **任务 2**：`imshow` 需要桌面环境，纯命令行（无 GUI）下无法显示。
