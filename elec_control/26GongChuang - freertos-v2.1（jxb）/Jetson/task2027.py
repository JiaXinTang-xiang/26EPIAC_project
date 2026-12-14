"""2027智能搬运任务码；只解析任务，不执行抓取或底盘调度。"""
import re


COLOR_CODES = {1: "red", 2: "yellow", 3: "blue", 4: "green", 5: "black", 6: "light_blue"}
COLOR_NAMES = {"red": "红", "yellow": "黄", "blue": "蓝", "green": "绿", "black": "黑", "light_blue": "浅蓝"}


def parse_task(text):
    """解析四组任务，返回两批顺序及各工位位置；第二批暂存按同色叠放推导。"""
    if not isinstance(text, str) or not re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", text.strip()):
        raise ValueError("2027任务码需为四组三位数，例如156+123+516+231")
    groups = [list(map(int, group)) for group in text.strip().split("+")]
    first, places, second, rough = groups
    if len(set(first)) != 3 or set(first) != set(second) or len(set(second)) != 3:
        raise ValueError("每批需三个不同颜色，且两批颜色集合相同")
    if sorted(places) != [1, 2, 3] or sorted(rough) != [1, 2, 3]:
        raise ValueError("放置位置必须分别为1、2、3的排列")
    storage = dict(zip(first, places))

    def batch(colors, processing, temporary):
        """每一项的位置与该批颜色顺序一一对应。"""
        return {"color_codes": colors, "colors": [COLOR_CODES[c] for c in colors],
                "rough_positions": processing, "storage_positions": temporary}

    return {"code": text.strip(), "rule_year": 2027, "groups": groups,
            "selected_colors": [COLOR_CODES[c] for c in first],
            "batch1": batch(first, places, places.copy()),
            "batch2": batch(second, rough, [storage[c] for c in second])}
