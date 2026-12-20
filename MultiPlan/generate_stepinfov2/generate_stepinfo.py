"""
船舶台阶结构生成 — 主程序

使用方法:
  1. 准备 data/shape.igs 和 data/x_list.json
  2. 运行: E:\\conda\\envs\\s0\\python.exe main.py
"""

import json
import os
import sys
import numpy as np
from tqdm import tqdm
import pandas as pd
import sys
from pathlib import Path

parent_dir = Path(__file__).resolve().parent
sys.path.insert(0, str(parent_dir))

from turn import build_json_list_1

from hull_processor import (
    load_iges,
    get_bounding_box,
    get_midship_max_y,
    build_compartment_envelope,
)
from step_generator import generate_steps

VISUALIZE_PYTHON = r"E:\conda\python.exe"  # 可视化使用的 Python（需有 matplotlib）
# MIN_CLEARANCE = 1000                       # 向内拐角距线型最小距离 (mm)
NUM_SECTIONS = 4                           # 每舱段截面采样数

def _try_plot(output_dir):
    """在独立子进程中运行可视化脚本，使用单独的 Python 以避免 DLL 冲突。"""
    import subprocess
    vis_script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "visualize.py")
    if not os.path.isfile(vis_script):
        print("[提示] visualize.py 不存在，跳过可视化")
        return
    python_exe = VISUALIZE_PYTHON if os.path.isfile(VISUALIZE_PYTHON) else sys.executable
    print(f"\n正在生成可视化图片 (使用 {python_exe}) ...")
    try:
        ret = subprocess.run([python_exe, vis_script, output_dir], timeout=120)
        if ret.returncode != 0:
            print(f"[警告] 可视化脚本退出码: {ret.returncode}")
    except Exception as e:
        print(f"[警告] 可视化失败: {e}")


def _load_compartments(x_json_file):
    with open(x_json_file, 'r', encoding='utf-8') as f:
        compartments = json.load(f)

    if isinstance(compartments, dict):
        compartments = compartments.get('compartments') or compartments.get('x_list')

    if not compartments:
        raise ValueError(f"舱段列表为空或格式无效: {x_json_file}")

    return compartments


def generate_stepinfo(
        unit_z=2895,        # 0.1 变幅布置
        unit_y=2520,        # 0.9 纵向间距
        y_start=2730,       # 0.8 第一个纵桁
        z_start=2300,       # 0.5 双层底高度
        z_second=5195,      # 0.6 4平台高度
        z_max=32500,        # 0.3 主甲板高度；None 表示使用包络线最高 Z
        deltay=2400,         # 0.7 双壳宽度
        place=None,          # 阈值所在文件位置
        shape=None           # 船壳igs所在位置
):
    data_root = "data"
    if os.path.isabs(shape) or os.path.dirname(shape):
        igs_file = os.path.normpath(shape)
    else:
        igs_file = os.path.join(data_root, shape)
    x_json_file = os.path.join(data_root, 'x_list.json')

    df = pd.read_excel(place, sheet_name = "阈值", header=None)
    MIN_CLEARANCE = float(df.iloc[1,1])
    # print(MIN_CLEARANCE)

    if not os.path.isfile(x_json_file):
        print(f"错误: 舱段列表文件不存在 -> {x_json_file}")
        print("请检查 data/x_list.json 是否存在后重新运行。")
        sys.exit(1)

    compartments = _load_compartments(x_json_file)

    if not os.path.isfile(igs_file):
        print(f"错误: IGES 文件不存在 -> {igs_file}")
        print("请检查 data/shape.igs 是否存在后重新运行。")
        sys.exit(1)

    output_dir = os.path.join(data_root, 'stepinfo')
    os.makedirs(output_dir, exist_ok=True)

    print(f"加载 IGES 模型: {igs_file}")
    shape = load_iges(igs_file)

    bbox = get_bounding_box(shape)
    print(f"模型包围盒:")
    print(f"  X: [{bbox[0]:.0f}, {bbox[3]:.0f}]")
    print(f"  Y: [{bbox[1]:.0f}, {bbox[4]:.0f}]")
    print(f"  Z: [{bbox[2]:.0f}, {bbox[5]:.0f}]")

    safe_x, max_y = get_midship_max_y(shape)

    # safe_y是内舱壁定位
    safe_y = max_y - deltay
    if safe_y <= 0:
        print(f"错误: safe_y <= 0 (maxY={max_y:.2f}, deltay={deltay:.2f})")
        sys.exit(1)

    print("中间剖面安全 Y:")
    print(f"  safe_x: {safe_x:.2f}")
    print(f"  maxY  : {max_y:.2f}")
    print(f"  safe_y: {safe_y:.2f}  (maxY - deltay)")

    results = {}

    for idx, (x_start, x_end) in tqdm(enumerate(compartments), total=len(compartments)):
        comp_name = f"compartment_{idx + 1}"
        print(f"\n{'='*50}")
        print(f"舱段 {idx + 1}: X=[{x_start}, {x_end}]")
        print(f"{'='*50}")

        configured_z_max = z_max
        effective_z_max = None

        try:
            env_z, env_y, sections = build_compartment_envelope(
                shape, x_start, x_end, num_sections=NUM_SECTIONS
            )
            print(f"  包络线 Z 范围: [{env_z[0]:.0f}, {env_z[-1]:.0f}]")
            print(f"  包络线 Y 范围: [{env_y.min():.0f}, {env_y.max():.0f}]")

            configured_z_max = None if z_max is None else float(z_max)
            envelope_z_max = float(env_z[-1])
            effective_z_max = (
                envelope_z_max
                if configured_z_max is None
                else min(configured_z_max, envelope_z_max)
            )
            if effective_z_max <= z_start:
                raise ValueError(
                    f"z_max 无效: effective_z_max={effective_z_max:.2f} <= z_start={z_start:.2f}"
                )
            print(f"  配置 Z_MAX : {configured_z_max if configured_z_max is not None else '自动'}")
            print(f"  实际 Z_MAX : {effective_z_max:.0f}")

            np.savetxt(
                os.path.join(output_dir, f"{comp_name}_envelope.csv"),
                np.column_stack([env_z, env_y]),
                header="Z,Y", delimiter=",", comments="", fmt="%.2f"
            )
            print('-' * 50)
            print(safe_y)
            steps = generate_steps(
                env_z, env_y, z_start, z_second, unit_z, unit_y, MIN_CLEARANCE,
                y_start=y_start, safe_y_limit=safe_y, z_max=configured_z_max
            )
            print(f"  生成台阶数: {len(steps)}")

            for i in range(1, len(steps)):
                prestep = steps[i-1]
                curstep = steps[i]
                curstep['Y1'] = prestep['Y2']    

            if steps:
                z_vals = [s['Z'] for s in steps]
                y2_vals = [s['Y2'] for s in steps]
                right_edge_gap = safe_y - max(y2_vals)
                right_edge_reached = abs(right_edge_gap) <= 1e-6
                print(f"  台阶 Z 范围 : [{min(z_vals):.0f}, {max(z_vals):.0f}]")
                print(f"  台阶 Y2 范围: [{min(y2_vals):.0f}, {max(y2_vals):.0f}]")
                print(f"  最右侧目标 Y: {safe_y:.0f}  达到: {right_edge_reached}")
            else:
                right_edge_gap = safe_y
                right_edge_reached = False

            results[comp_name] = {
                'x_range': [x_start, x_end],
                'safe_x': safe_x,
                'max_y': max_y,
                'safe_y': safe_y,
                'right_edge_target_y': safe_y,
                'right_edge_reached': right_edge_reached,
                'right_edge_gap': right_edge_gap,
                'y_start': y_start,
                'unit_z': unit_z,
                'unit_y': unit_y,
                'deltay': deltay,
                'min_clearance': MIN_CLEARANCE,
                'z_max': configured_z_max,
                'effective_z_max': effective_z_max,
                'steps': steps,
            }

            csv_path = os.path.join(output_dir, f"{comp_name}_steps.csv")
            with open(csv_path, 'w', encoding='utf-8') as f:
                f.write(
                    "Z,Y1,Y2,"
                    "clearance_outer_bottom,clearance_outer_mid,"
                    "clearance_outer_top,clearance_min\n"
                )
                for s in steps:
                    clearances = s.get('clearances', {})
                    bottom = clearances.get('outer_bottom', {}).get('distance', 0.0)
                    mid = clearances.get('outer_mid', {}).get('distance', 0.0)
                    top = clearances.get('outer_top', {}).get('distance', 0.0)
                    min_dist = clearances.get('min', 0.0)
                    f.write(
                        f"{s['Z']:.2f},{s['Y1']:.2f},{s['Y2']:.2f},"
                        f"{bottom:.2f},{mid:.2f},{top:.2f},{min_dist:.2f}\n"
                    )
            print(f"  台阶 CSV -> {csv_path}")

        except Exception as e:
            print(f"  处理出错: {e}")
            results[comp_name] = {
                'x_range': [x_start, x_end],
                'safe_x': safe_x,
                'max_y': max_y,
                'safe_y': safe_y,
                'right_edge_target_y': safe_y,
                'right_edge_reached': False,
                'right_edge_gap': safe_y,
                'y_start': y_start,
                'unit_z': unit_z,
                'unit_y': unit_y,
                'deltay': deltay,
                'min_clearance': MIN_CLEARANCE,
                'z_max': configured_z_max,
                'effective_z_max': effective_z_max,
                'steps': [],
                'error': str(e),
            }

    json_path = os.path.join(output_dir, "steps_result.json")
    with open(json_path, 'w', encoding='utf-8') as f:
        json.dump(results, f, ensure_ascii=False, indent=2)
    print(f"\n汇总 JSON -> {json_path}")


    json_path_1 = os.path.join(output_dir, "dk2_sections.json")
    build_json_list_1(json_path, json_path_1, safe_y)
    # 此处为全舱段信息备份，在单舱段方案执行时仍有部分函数的实现依赖全舱段信息文件
    json_path_2 = os.path.join(output_dir, "dk2_sections_1.json")
    build_json_list_1(json_path, json_path_2, safe_y)
    print(f"\nDK JSON -> {json_path_1}")

    _try_plot(output_dir)
    print("\n全部完成。")
    return results


if __name__ == "__main__":
    generate_stepinfo(
        unit_z=2895,        # 0.1 变幅布置
        unit_y=2620,        # 0.9 纵向间距
        y_start=2830,       # 0.8 第一个纵桁
        z_start=2430,       # 0.5 双层底高度
        z_second=5295,      # 0.6 4平台高度
        z_max=32150,        # 0.3 主甲板高度；None 表示使用包络线最高 Z
        deltay=2450         # 0.7 双壳宽度
    )
