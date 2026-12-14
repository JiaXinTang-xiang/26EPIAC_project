"""比赛任务码校验：仅依赖标准库，供视觉识别和串口协议共用。"""

import re


def parse_task_code(text):
    """校验 CCC+PPP+CCC+PPP 并返回四组数值，非法时抛 ValueError。

    两批各三色不重复、颜色集合相同，位置组为1/2/3排列。
    不拼接多帧内容，不依赖OpenCV、YOLO、串口或硬件设备。
    """
    if not isinstance(text, str) or not re.fullmatch(
        r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", text
    ):
        raise ValueError("需要 CCC+PPP+CCC+PPP；颜色 1~6，靶号 1~3")
    first_colors, first_positions, second_colors, second_positions = (
        [int(char) for char in group] for group in text.split("+")
    )
    if len(set(first_colors)) != 3 or len(set(second_colors)) != 3:
        raise ValueError("每批三种颜色不能重复")
    if set(first_colors) != set(second_colors):
        raise ValueError("两批颜色集合必须相同")
    if set(first_positions) != {1, 2, 3} or set(second_positions) != {1, 2, 3}:
        raise ValueError("每组靶号必须是 1/2/3 的排列")
    return {
        "first_colors": first_colors, "first_positions": first_positions,
        "second_colors": second_colors, "second_positions": second_positions,
    }
