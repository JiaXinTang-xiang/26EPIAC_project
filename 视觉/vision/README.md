# 视觉运行与联调

| 要查什么 | 文档 |
| --- | --- |
| 扫码、两批抓放、板间交接和返程 | [整车全流程方案](../整车全流程方案_讨论稿.md) |
| 实际模型类别、拍摄标注、相机参数和工作位标定 | [模型、采样与相机标定](../camera_calibration/README.md) |
| 串口字段、CRC、固定 HEX 向量 | [视觉通信协议](通信协议.md) |

## 启动

在仓库根目录运行 Python 模块。目录重构后，旧 `run.sh` 直接执行 `main.py` 会找不到 `视觉` 包。

```bash
cd /home/jiaxintang/桌面/26EPIAC_project
vision_python=/home/jiaxintang/yolo-project/.venv/bin/python
"$vision_python" -m 视觉.vision.main
```

默认待机，点击窗口后按键。重复选择同一模式会重新观察。识别数据显示在窗口，终端只提示启动、模式切换、连接和必要错误。

| 按键 | 功能 | 当前默认配置加载 |
| --- | --- | --- |
| `1` | HJ 相机解码并显示完整四组任务码 | OpenCV 二维码解码 |
| `2` | Generic 物料识别 | `视觉/best_color.pt`，红、紫、浅蓝 |
| `3` | Generic 空靶识别入口 | `视觉/best_object.pt`，当前文件实际为五色物料，编号靶需指定有效的独立权重 |
| `Esc` | 退出并释放设备 | 也可关闭窗口或 Ctrl+C |

权重文件可独立运行，完整的三模式测试需核对 `models.material` 与 `models.ring` 各自指向正确权重。未知颜色或靶号会以 `TEST/UNKNOWN` 显示，在串口上为 0。新权重的类别与映射见 [模型和类别](../camera_calibration/README.md#模型和类别)。

```bash
# 使用自备配置，模型和标定路径相对于该配置文件
"$vision_python" -m 视觉.vision.main --config /实际路径/config.json
# 原图对照，窗口显示 RAW
"$vision_python" -m 视觉.vision.main --raw
# 有界诊断，退出条件为时长或帧数先达到
"$vision_python" -m 视觉.vision.main --headless --mode material --duration 15 --max-frames 30
```

两路相机按 by-id 绑定，配置 640×480、30 FPS，各自采集并保存最新帧。当前模式才运行对应识别，首次用到模型时加载，之后缓存。默认两路各用自己的参数去畸变，界面标记 `UNDISTORTED`。更换机器时在 Jetson 的 Python 环境核对 PyTorch/CUDA、OpenCV、Ultralytics 和 pyserial，重新核对设备路径、成像模式及实际帧率。

## 串口联调

**适配器自环。** 短接适配器自己的 TXD 和 RXD，端口替换成实际设备。此程序只测试串口和 CRC，历史实测在 `/dev/ttyACM0` 上三组数据均通过。结束后拔掉短接线再接对端。

```bash
"$vision_python" -m 视觉.vision.serial_loopback /dev/ttyACM0
# 逐组查看发送和回读的字节
"$vision_python" -m 视觉.vision.serial_loopback /dev/ttyACM0 --hex
```

**两端对包。** 当另一端是串口工具或已接入二进制协议的 STM32 时，按 115200、8N1、无流控设置串口，每个串口由一个程序打开。

```bash
"$vision_python" -m 视觉.vision.main --serial-port /dev/ttyACM0 --serial-coordinate-space undistorted_image_px
# 需要原图像素的旧接收端
"$vision_python" -m 视觉.vision.main --raw --serial-port /dev/ttyACM0
# 打印可复制的 HEX，不打开串口
"$vision_python" -m 视觉.vision.protocol_tool mode material --request-id 2
"$vision_python" -m 视觉.vision.protocol_tool query --request-id 2
```

先发 `7F` 对包，再核对模式 ACK、结果请求号和字段。启动参数加 `--serial-debug` 可查看读写字节及限频的 CRC/长度/半帧异常。读到的一行可能是一段字节、半帧或多帧，核对时按 `LEN` 分帧。收到 0 字节先查设备、连线和端口占用。

隔离测试用的机械臂 `STATUS / QR / OBSERVE / PICKPLACE / FINISH` 当前是 USART6 文本命令。完整接车还需要机械臂固件解析视觉二进制帧，再用结果推进本地动作。当前模拟放行脚本会在每个作业站等待一秒后发 `FINISH`，适用于跑路线和交接验证。

## 配置与验证

- [config.json](config.json) 设置相机路径、两套标定、权重、置信度、推理设备和扫码确认参数。实际帧的分辨率须匹配配置与标定。检测框触及重映射无效边缘时会被过滤。
- [camera.py](camera.py) 和 [image_correction.py](image_correction.py) 负责采集与矫正。[recognition.py](recognition.py) 负责名称映射、模型推理和二维码确认。[main.py](main.py) 串起识别、画面与模式。
- 窗口的坐标为实际输入识别图上的框中心。采集时间为主机读帧完成时刻。内部记录含检测框、置信度和帧号，线上字段由 [通信协议](通信协议.md) 定义。

```bash
# 构造图像和虚拟串口回归，从仓库根目录执行
PYTHONPATH="$PWD" "$vision_python" -m unittest discover -s 视觉/vision/tests -v
```

39 项软件回归覆盖二维码、去畸变、帧打包、虚拟串口及结果过期。此前实际相机已跑过采集、矫正和模型推理，适配器自环也已通过。实际装车条件下的识别和定位精度、机械臂二进制协议、实物抓放与整车流程分别验收。
