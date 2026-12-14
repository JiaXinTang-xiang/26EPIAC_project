# 模型、采样与相机标定

HJ 用于二维码，Generic 随机构移动，用于物料、编号靶、地面取回与同色码垛。两个 YOLO 模型共享 Generic 图像，按任务选择权重。整车与动作时序见 [整车全流程方案](../整车全流程方案_讨论稿.md)。

## 模型和类别

| 当前文件 | 从权重读到的类别（按模型索引） | 使用方向 |
| --- | --- | --- |
| [best_color.pt](../best_color.pt) | `red`、`purple`、`light_blue` | 旧测试物料权重，紫色在线上为 0 |
| [best_object.pt](../best_object.pt) | `red`、`green`、`light_blue`、`yellow`、`black` | 新五色物料权重，六色中的蓝 `blue` 尚未包含 |
| 编号靶权重 | 目标类别为 `ring1/2/3` | 历史版本 `1d5028f^` 的 `best_object.pt` 包含这三类，当前目录的同名文件已换成五色物料 |

当前 [config.json](../vision/config.json) 的物料入口仍指向旧测试权重，空靶入口仍指向 `best_object.pt`。新五色使用物料模式时已有名称映射。联调前核对两路模型路径，实际类别顺序以加载的权重为准。

| 比赛颜色号 | 1 | 2 | 3 | 4 | 5 | 6 |
| --- | --- | --- | --- | --- | --- | --- |
| 类别名 | `red` | `yellow` | `blue` | `green` | `black` | `light_blue` 或 `lightblue` |

靶号 1/2/3 由 `ring1/2/3` 映射。YOLO 的 `class_id` 是模型内部索引，通信编号按名称显式转换。数据集和权重各自保留类别顺序，新类可追加。原料盘、左／右／下抓取位、停稳和动作成功由现场几何与状态机处理。二维码内容交给解码器。

## 拍摄与标注

- **物料**用可见整件外接框，覆盖顶面和可见侧面。转盘、车载仓、地面、码垛处的同色物料用同一类。同色多件可辨时分别标注。严重遮挡、截断或颜色不明的样本单独复核，截断框以画面边界为限。
- **编号靶**按中心数字分 1/2/3 类，一个框覆盖完整同心评分环与中心数字，沿最外圈的外接矩形标注。两处工位共用类别。部分遮挡且仍能确认编号、完整边界时按整靶标，数字完全遮挡的图先留作遮挡评估。
- 训练图按对应模型标出所有可辨认实例。两套模型各导出一份标签。历史九类标签只有确认索引为靶 `0–2`、物料 `3–8` 时，才可对物料索引减 3 取出原顺序。转换当前权重或数据时，以其类别表做显式对应。
- 用实际上车的机位、镜头和工作距离拍摄。覆盖蓝/浅蓝同框、黑色和阴影、真实反光和遮挡、原料剩 3/2/1 件、空盘、抢占视野的夹爪和托盘、两工位全部靶号、第一层与第二层物料。二维码另测两起点的视野、不同位置、距离和倾角。
- 保留原图与拍摄批次，去除近重复帧，按批次或视频段划分训练、验证、测试集。每类约 100～200 张有明显区别的样本可作为采集起点，正式以独立实拍识别率、坐标误差和端到端延迟验收。记录使用原图或矫正图，便于重现部署输入。

## 当前标定参数与坐标

| 相机 | 视觉程序使用的参数 | 640×480 标定记录 |
| --- | --- | --- |
| HJ | [camera_params_HJ.yaml](params/camera_params_HJ.yaml) | 22 帧，RMS 约 0.791 px |
| Generic | [charuco_params_Generic.yaml](params/charuco_params_Generic.yaml) | 34 帧，RMS 约 1.031 px，已记录设备路径 |

[params/camera_params.yaml](params/camera_params.yaml) 保留 HJ 快照，供三角形工具默认读取。实际配置分别使用 `correction.qr/work`。标定 YAML 的 `camera_matrix` 是 3×3 内参 K（焦距、主点单位 px），`dist_coeffs` 常为 `k1,k2,p1,p2,k3`，另有图像宽高、总体 RMS、帧数，部分文件含逐帧 RMS、实物尺寸和设备路径。HJ 旧快照缺设备字段，需核对相机归属。

识别程序按固定 `alpha=0` 计算 `Knew` 并预计算映射表，每帧 remap。输出仍为 640×480，左上为原点，u 右、v 下。原始点做 PnP 使用 `K+D`，矫正后的点使用 `Knew+零畸变`。更换相机、焦距、成像尺寸或裁剪时，重新核对标定及参考像素。标定文件设备字段存在时须与配置匹配。

**抓放还要做工作位标定。** Generic 的安装焦距固定时可复用内参，每个观察姿态的相机与夹爪、车体和目标平面关系要分别测量。原料盘上特征点、地面靶心、下层物料顶面使用各自已验证的对应关系。固定抓取先标左／右／下图像范围及各位置的执行预设。圆环使用 YOLO 编号和 ROI，再用同心边缘/圆或椭圆拟合细化，使用实际平面上的标定点检查拟合偏差。实拍验证画面边缘、重复回到观察位后的点差，以及抓放误差。报告 RMS 可辅助筛查，最终精度依据独立测量。

## 重标定和测距工具

在仓库根目录执行 `cd 视觉/camera_calibration` 后使用下列命令。Linux 已有 CMake、g++ 和含 ArUco 的 OpenCV 时可直接编译。本包使用旧式 API，在 OpenCV 4.5.4 环境构建过，新 API 环境须检查兼容性。

```bash
cmake -S . -B build
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

两种棋盘均保持原纵横比打印，打印图画布尺寸和相机分辨率各自独立。实物尺寸量好后以**米**传入。标定时关闭其他相机程序，`--camera` 选择与运行配置相同的 by-id 路径，`--output` 先写新文件。搬家后重新构建以更新工程中的资源路径。

| 工具 | 实物与常用参数 |
| --- | --- |
| [ChArUco](charuco/charuco_9x6_5x5_640x480.png) | 9×6 方格、5×5_50 字典、27 标记，实物格子 24 mm、标记外边 18 mm 时用 `--square=0.024 --marker=0.018` |
| [普通棋盘](chessboard/chessboard_9x6_640x480.png) | 9×6 内角点、10×7 方格，25 mm 格子时用 `--square=0.025` |
| [三角形](validation/triangle_print.png) | 外、内同心同向，边长分别为 96、56 mm，默认 `--side=0.096 --inner-side=0.056` |

```bash
./build/charuco/charuco_calibrate --square=0.024 --marker=0.018 --output=charuco_new.yaml --camera=/dev/v4l/by-id/实际相机
./build/chessboard/calibrate --square=0.025 --output=chessboard_new.yaml --camera=/dev/v4l/by-id/实际相机
# 检查打印版图案布局
./build/charuco/charuco_calibrate --check-image=charuco/charuco_9x6_5x5_640x480.png
```

按 `c` 捕获、`s` 计算保存、`q` 或 Esc 退出。建议 20～30 张不同距离、覆盖中心和四边四角、含多方向倾斜的清晰帧。ChArUco 最少 10 帧，捕获要求至少 20 角点和清晰度 >50，计算时可迭代剔除 >1.5 px 的最差帧，到最低帧数为止。普通棋盘要求 54 个内角点可见，最少 12 帧。剔除过多或覆盖不足时重采。保留原图和独立验收样本更便于复核。若需重新生成打印图，`./build/generate_boards .` 会覆盖两张棋盘 PNG。

```bash
# 例：光心到三角形重心的实测斜距 0.50 m
./build/triangle_pnp --params=charuco_new.yaml --side=0.096 --inner-side=0.056 --distance=0.50 --camera=/dev/v4l/by-id/实际相机
# 只检查打印源图的检测
./build/triangle_pnp --detect-only --image=validation/triangle_print.png
```

按 `p` 打印结果，`q` 退出。内外六点需清晰可见，使用边缘及直线拟合后做 PnP。X 向右、Y 向下、Z 沿光轴向前，`tvec` 单位米，`Z` 是深度，`norm(tvec)` 是光心到公共重心的斜距。对称性和平面位姿存在歧义，工具只验证测距，不输出唯一朝向。距离按光心到靶标重心实量，建议多个距离和视场位置重复验证。工具当前只显示或输出结果，正式串口使用 [视觉通信协议](../vision/通信协议.md)。
