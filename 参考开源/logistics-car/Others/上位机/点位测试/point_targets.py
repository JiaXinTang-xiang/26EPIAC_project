"""从路径规划的唯一配置源读取点位测试目标。"""

from __future__ import annotations

import importlib.util
from pathlib import Path
from types import ModuleType


def _load_planner_config() -> ModuleType:
    config_path = (
        Path(__file__).resolve().parents[1]
        / "路径规划"
        / "path_planner"
        / "planner_config.py"
    )
    spec = importlib.util.spec_from_file_location("logistics_planner_config", config_path)
    if spec is None or spec.loader is None:
        raise ImportError(f"无法加载路径规划配置：{config_path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_CONFIG = _load_planner_config()
NAVIGATION_POINTS = dict(_CONFIG.MISSION_DEBUG_NAVIGATION_POINTS)
AREA_WAITING_POINTS = dict(_CONFIG.MISSION_DEBUG_AREA_WAITING_POINTS)

# 两个桌面工具连接同一个 USART1，默认连接配置也保留单一来源。
DEFAULT_PORT = _CONFIG.GUI_DEFAULT_PORT
DEFAULT_BAUDRATE = _CONFIG.GUI_DEFAULT_BAUDRATE
