# 参考工程 YOLO 类别核查与实际识别对象

记录日期：2026-11-14。当前以省赛视觉为范围，按你的说明暂不考虑避障，国赛再看。

当前确定的类别与采集规范见 [YOLO类别与拍照标注规范.md](<C:/Users/JXT/Desktop/26工创赛/YOLO类别与拍照标注规范.md>)：靶子模型识别 1/2/3 号放置靶，共 3 类；物料模型识别六色物料，共 6 类。两个模型独立，各自从 0 编号；不检测转盘。类别编号以该文件为准。

## 1. 先说核查结果

**本地 `参考开源` 的 7 个工程，均未找到 YOLO 模型、YOLO 推理代码或 YOLO 训练类别表。因此目前没有可以照搬的“参考工程 YOLO 类别清单”。**

这些项目里的颜色编号、圆环编号、串口模式号，分别表示颜色、工位或功能，不是 YOLO 的 `class_id`。下面把实际识别对象全部列出，方便我们后面选择哪些交给 YOLO。

本次核查包括：

- 遍历全部七个目录的文件，检查常见权重/部署文件，如 `.pt`、`.pth`、`.onnx`、`.rknn`、`.engine`、`.kmodel`、`.mud`、`.tflite`、`.weights`，并查找标签、数据集、`names`/类别配置入口。
- 搜索源码与配置中的 YOLO、Ultralytics、ONNX Runtime、Darknet、模型加载及类别名等关键字；用独立文件遍历复核，避免 Git 忽略规则造成漏查。
- 检查两份 ZIP 的内部文件名和可读源码：`Chassis_v2.0.zip`、`蓝牙调试器app工程.zip`，没有找到 YOLO/模型相关内容。
- 查看 `GCS` 的 `机械建模.rar` 文件清单，内容为机械模型与目录，未发现视觉模型或类别文件；未解包运行。
- 搜索本地技术报告 PDF、三份 DOCX、两份 XLSX 的文字，未找到 YOLO 或模型类别说明。
- 排除了 `.git` 和 `.pio` 第三方构建/依赖目录；未将在线链接背后的外部资源视为已经核实。

以上结论仅针对当前本地资料，不代表作者其他未提供的仓库或在线资源中绝对没有 YOLO。

## 2. 各工程实际识别哪些对象

| 工程 | 是否找到 YOLO 类别表 | 实际区分的物料类别 | 其他检测对象/输出 | 实现方式 |
|---|---|---|---|---|
| `cyqm_vision_gongxun` | 未找到 | 红、黄、蓝、绿、黑、浅蓝，共 6 色 | 转盘真实外圆；三圆环；中间环；上/下基准长边；左/右/下抓取位颜色；运动与接近停稳状态 | HSV、轮廓、霍夫圆、圆/椭圆拟合、直线及几何、多帧判定 |
| `2025GongChuang_AGV` | 未找到，初赛/决赛均检查 | 红、绿、蓝，共 3 色 | 二维码；红/绿/蓝色环；物料/色环相对准心偏差 | OpenCV/ZBar 解码，HSV 质心，霍夫圆加颜色筛选 |
| `2025智能物流搬运_视觉_XAUT_20250815` | 未找到 | 红、绿、蓝，共 3 色 | 二维码；三个圆；三物料推算盘心；指定颜色目标；左右颜色排列；已放物料辅助码垛定位 | HSV、最小外接矩形、霍夫圆、排序与几何、卡尔曼平滑 |
| `GongXun2025` | 未找到 | 红、绿、蓝，共 3 色 | 二维码；指定颜色的圆环区域/色块中心 | Maix 扫码 API、HSV、最大轮廓质心；名为圆环的函数实际按色块定位 |
| `gcs-gold-medal` | 未找到 | 红、绿、蓝，共 3 色 | 二维码；圆形物料中心；三个转盘 ROI 的颜色；色环粗/精定位；码垛相关圆心；另有边线角度函数 | ZBar、HSV、霍夫圆、ROI、历史统计；直线函数在分发处未启用 |
| `2023-training-master-code` | 未找到 | 主比赛逻辑为红、绿、蓝，共 3 色 | 二维码；圆心；上下层各自颜色排列；左右区域面积差；独立直线实验 | MaixPy LAB 色块、内置 QR/圆/线 API；部分串口示例另设黑/红色块，不是新增 YOLO 类别 |
| `GCS` | 未找到 | 无视觉源码可确认 | 机械模型含相机和树莓派部件 | 不能据机械模型推断识别类别 |

补充：圆环的 1/2/3 是放置位编号；“粗加工区”“暂存区”“码垛”常是程序切换的场景/功能，不意味着分别训练成一个类别。二维码解码输出的是任务字符串，也不意味着现有工程训练过 `qrcode` 类。

## 3. 颜色编号与 YOLO 类别编号别混用

### 六色工程 `cyqm_vision_gongxun`

真实配置来自 [material_color_thresholds.json](<C:/Users/JXT/Desktop/26工创赛/参考开源/cyqm_vision_gongxun/code/config/material_color_thresholds.json>)。

| 项目颜色编号 | 配置名称 | 中文 |
|---|---|---|
| 1 | `red` | 红 |
| 2 | `yellow` | 黄 |
| 3 | `blue` | 蓝 |
| 4 | `green` | 绿 |
| 5 | `black` | 黑 |
| 6 | `light_blue` | 浅蓝 |

其物料上报中的 0 表示空位；这是协议状态，不是一个“空物料”检测类别。

### 往届三色工程

`2025GongChuang_AGV`、XAUT、`gcs-gold-medal`、2023 工程的主要颜色语义为 **1=红、2=绿、3=蓝**。`GongXun2025` 的主要视觉回传用 **0xC0=红、0xC1=绿、0xC2=蓝**。

所以把旧代码数字 2 直接接本届主控，会把“绿”理解成“黄”。如果我们训练 YOLO，常见类别索引从 0 开始，应显式转换成比赛颜色号，不要共用一套数字含义。

## 4. 后面回看代码的位置

| 工程 | 直接看这里 |
|---|---|
| cyqm 六色 | [material_pickup_detector.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/cyqm_vision_gongxun/code/material_pickup_detector.py>)：`_find_regions`、`_assign_slots`；[颜色标定.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/cyqm_vision_gongxun/code/颜色标定.py>)：`COLOR_SPECS` |
| cyqm 工位/盘 | [ring_station_detector.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/cyqm_vision_gongxun/code/ring_station_detector.py>)；[stacked_ring_detector.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/cyqm_vision_gongxun/code/stacked_ring_detector.py>)；[turntable_detector.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/cyqm_vision_gongxun/code/turntable_detector.py>) |
| AGV 三色/扫码 | [决赛 video_processor.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/2025GongChuang_AGV/程序/上位机/国赛决赛/video_processor.py>)：`process_qr_code`、`hsv_binary_one`、`detect_material`、`detect_color_circle`；初赛同名文件也没有 YOLO |
| XAUT | [TransportCAR_OSS_1.0.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/2025智能物流搬运_视觉_XAUT_20250815/TransportCAR_OSS_1.0.py>)：`color_blocks_position_WL`、`color_circle_position`、`unit` 各分支 |
| GongXun | [视觉 main.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/GongXun2025/视觉代码/main.py>)：`scan_color_plus`、`scan_color_circle`、`find_qrcodes` |
| gold-medal | [zongchengxu20250724chusai.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/gcs-gold-medal/cv2_python/zongchengxu20250724chusai.py>)：`run_erweima`、`run_wukuaiyuanxin_A`、`run_sehuanyuanxin2`、`run_maduoyuanxin2` |
| 2023 | [通讯协议.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/2023-training-master-code/python颜色识别/通讯协议.py>)：`color_template` 和各模式；[串口通讯协议2.py](<C:/Users/JXT/Desktop/26工创赛/参考开源/2023-training-master-code/python颜色识别/串口通讯协议2.py>) 主要是通用串口/色块示例 |

## 5. 我们确定的首版类别

这是我们自己的方案，不是参考工程已有的 YOLO 标签。按你的要求分为两个独立模型：靶子模型 class_id 0～2 为 `ring1`、`ring2`、`ring3`；物料模型 class_id 0～5 为 `red`、`yellow`、`blue`、`green`、`black`、`lightblue`。各自编号结合模型/对象类型解释，分别训练与部署；后续不合适再考虑合并。转盘不标注，原料区只检测物料。详细类别表与边界约定统一见前述采集规范。

三个靶类按中心数字分类，每个框包含完整同心评分环与数字，不只框数字。数字完全遮挡时不能指望单帧识别编号，可结合遮挡前的位置记录。

二维码用解码器；省赛不增加障碍物类。粗加工区/暂存区场景、左右下槽位、物料在动/停稳、抓取/放置成功，作为几何关系、时序状态或验收逻辑处理。

**定位边界：** 普通 YOLO 检测框中心只是图像框中心，不一定是夹取点、圆环几何中心或码垛接触中心；不能把有检测框等同于已达到毫米级定位精度。

## 6. 本轮边界

已完成本地参考工程的 YOLO 与识别对象核查；未搜索额外网络工程，未下载模型，未采集数据、训练或实机评估。当前资料缺少可以直接分析的 YOLO 权重和标注数据集。
