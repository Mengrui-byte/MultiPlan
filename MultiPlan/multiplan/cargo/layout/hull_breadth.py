"""读取船宽/半船宽，用于双壳宽度对应的内壳 Y 面计算。

数据来源优先级：
1. 方案 JSON 中显式给出的半船宽（mm）；
2. 配置表「主尺度信息」的 MouldedBreadth（m）或「甲板舱口围输入」的 B（mm）；
3. 当前方案 `data/stepinfo/steps_result.json` 中的 `max_y`（mm）。

配置表两个字段不一致时，取与 `steps_result.json` 的 `max_y` 最接近的值，
避免只更新其中一个字段时取到旧船宽。返回值统一为半船宽，单位 mm。
读取失败返回 None，由调用方回退到 `y_list` 末项
（也等于半船宽 − 双壳宽度）。
"""
from __future__ import annotations

import json
import math
from pathlib import Path

from multiplan.paths import PROJECT_ROOT
from typing import Mapping


def _finite(value):
    if value is None or isinstance(value, bool):
        return None
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return result if math.isfinite(result) else None


def _breadth_to_half_mm(value):
    """型宽可能是 m（如 51）或 mm（如 51000），统一换成半船宽 mm。"""
    value = _finite(value)
    if value is None or value <= 0:
        return None
    breadth_mm = value * 1000.0 if value < 1000.0 else value
    return breadth_mm / 2.0


def _resolve_path(value, json_path, project_root):
    raw = str(value or "").strip().replace("\\", "/")
    if not raw:
        return None
    path = Path(raw).expanduser()
    candidates = []
    if path.is_absolute():
        candidates.append(path)
    else:
        if json_path:
            candidates.append(Path(json_path).resolve().parent / path)
        candidates.append(Path(project_root) / path)
        candidates.append(Path(project_root) / "data" / path.name)
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    return None


def read_config_half_breadth_candidates(config_path):
    """从配置表读所有可用的半船宽候选，返回 [(来源, mm)]。"""
    if not config_path:
        return []
    config_path = Path(config_path)
    if not config_path.is_file():
        return []
    try:
        import pandas as pd
    except Exception:
        return []

    candidates = []
    try:
        table = pd.read_excel(config_path, sheet_name="主尺度信息", header=None)
        for _, row in table.iterrows():
            name = str(row.iloc[0]).strip().lower().replace(" ", "").replace("_", "")
            if name in {"mouldedbreadth", "型宽", "breadth", "b"}:
                value = _breadth_to_half_mm(row.iloc[1])
                if value is not None:
                    candidates.append(("主尺度信息." + str(row.iloc[0]).strip(), value))
    except Exception:
        pass

    try:
        table = pd.read_excel(config_path, sheet_name="甲板舱口围输入", header=None)
        for _, row in table.iterrows():
            name = str(row.iloc[0]).strip().lower().replace(" ", "").replace("_", "")
            if name == "b":
                value = _breadth_to_half_mm(row.iloc[1])
                if value is not None:
                    candidates.append(("甲板舱口围输入.B", value))
    except Exception:
        pass
    return candidates


def read_config_half_breadth(config_path):
    """从配置表读型宽；配置表不存在或缺少字段时返回 None。"""
    candidates = read_config_half_breadth_candidates(config_path)
    return candidates[0][1] if candidates else None


def read_steps_half_breadth(project_root):
    """从 steps_result.json 的 max_y 读当前船壳半宽。"""
    project_root = Path(project_root)
    candidates = [
        project_root / "data" / "stepinfo" / "steps_result.json",
        Path.cwd() / "data" / "stepinfo" / "steps_result.json",
    ]
    seen = set()
    for path in candidates:
        try:
            resolved = path.resolve()
        except OSError:
            continue
        if resolved in seen or not resolved.is_file():
            continue
        seen.add(resolved)
        try:
            data = json.loads(resolved.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        values = []
        if isinstance(data, dict):
            for item in data.values():
                if isinstance(item, dict):
                    value = _finite(item.get("max_y"))
                    if value is not None and value > 0:
                        values.append(value)
        if values:
            return max(values)
    return None


def resolve_hull_half_breadth(scheme: Mapping[str, object], json_path=None,
                              project_root=None):
    """按优先级返回半船宽 mm；找不到返回 None。"""
    scheme = scheme if isinstance(scheme, Mapping) else {}
    for key in ("hull_half_breadth", "半船宽", "0.16_半船宽"):
        value = _finite(scheme.get(key))
        if value is not None and value > 0:
            return value * 1000.0 if value < 1000.0 else value

    root = Path(project_root) if project_root else PROJECT_ROOT
    config_path = _resolve_path(scheme.get("0.10_舱壁位置"), json_path, root)
    config_candidates = read_config_half_breadth_candidates(config_path)
    steps_half = read_steps_half_breadth(root)

    # 配置表可能同时有「主尺度信息.MouldedBreadth」和「甲板舱口围输入.B」。
    # 两者不一致时，优先选择与当前船壳 steps_result.max_y 最接近的值，
    # 避免只改了其中一个字段时取到旧船宽。
    if config_candidates and steps_half is not None:
        return min(config_candidates, key=lambda item: abs(item[1]-steps_half))[1]
    if config_candidates:
        return config_candidates[0][1]
    return steps_half
