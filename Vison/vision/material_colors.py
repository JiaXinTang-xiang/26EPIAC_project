"""赛题物料颜色编号，供两套物料识别共用。"""

MATERIAL_COLORS = {
    1: ("red", "红"), 2: ("yellow", "黄"), 3: ("blue", "蓝"),
    4: ("green", "绿"), 5: ("black", "黑"), 6: ("light_blue", "浅蓝"),
}
COLOR_IDS = {name: color_id for color_id, (name, _) in MATERIAL_COLORS.items()}
COLOR_IDS["lightblue"] = 6
