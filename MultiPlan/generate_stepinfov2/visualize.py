"""
台阶结构可视化脚本（独立运行，不依赖 pythonocc）

使用方法:
  E:\\conda\\envs\\s0\\python.exe visualize.py [输出目录]

默认读取 output/ 目录下的包络线和台阶 CSV 文件。
"""

import os
import sys
import json
import numpy as np


def plot_compartment(ax, env_csv, steps_csv, comp_name, x_range, unit_z):
    """在一个 axes 上绘制单个舱段的包络线和台阶轮廓。"""
    if os.path.isfile(env_csv):
        env = np.loadtxt(env_csv, delimiter=',', skiprows=1)
        ax.plot(env[:, 1], env[:, 0], 'b-', lw=2, label='外壳包络线')

    if os.path.isfile(steps_csv):
        with open(steps_csv, 'r', encoding='utf-8') as f:
            next(f, None)
            has_step_rows = any(line.strip() for line in f)

        if has_step_rows:
            data = np.loadtxt(steps_csv, delimiter=',', skiprows=1)
        else:
            data = np.empty((0, 3))

        if data.ndim == 1:
            data = data.reshape(1, -1)

        if data.size > 0 and data.shape[1] >= 3:
            data = data[data[:, 2] > 0]

        if data.size > 0 and data.shape[1] >= 3:
            oy, oz = [0], [data[0, 0]]
            for i in range(len(data)):
                y2 = data[i, 2]
                z = data[i, 0]
                next_z = data[i + 1, 0] if i + 1 < len(data) else z + unit_z
                oy.extend([y2, y2])
                oz.extend([z, next_z])
            ax.plot(oy, oz, 'r-', lw=1.5, label='台阶轮廓')

            for i in range(len(data)):
                y2 = data[i, 2]
                z = data[i, 0]
                ax.plot(y2, z, 'r.', ms=3)

    ax.set_xlabel('Y (mm)')
    ax.set_ylabel('Z (mm)')
    ax.set_title(f'{comp_name}  X: {x_range}')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')


def main():
    import matplotlib
    matplotlib.use('Agg')
    matplotlib.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei', 'DejaVu Sans']
    matplotlib.rcParams['axes.unicode_minus'] = False
    import matplotlib.pyplot as plt

    output_dir = sys.argv[1] if len(sys.argv) > 1 else "output"

    json_files = [f for f in os.listdir(output_dir) if f.endswith('.json')]
    if not json_files:
        print(f"在 {output_dir} 中未找到 JSON 结果文件")
        sys.exit(1)

    json_path = os.path.join(output_dir, 'steps_result.json')
    with open(json_path, 'r', encoding='utf-8') as f:
        results = json.load(f)

    print(f"加载结果: {json_path}")
    print(f"舱段数量: {len(results)}")

    if len(results) == 0:
        print("无数据可绘制")
        return

    steps_data = list(results.values())
    if steps_data and steps_data[0].get('steps'):
        s = steps_data[0]['steps']
        if len(s) >= 2:
            unit_z = s[1]['Z'] - s[0]['Z']
        else:
            unit_z = 300
    else:
        unit_z = 300

    n = len(results)
    fig, axes = plt.subplots(1, n, figsize=(10 * n, 8), squeeze=False)

    for i, (comp_name, data) in enumerate(results.items()):
        ax = axes[0, i]
        env_csv = os.path.join(output_dir, f"{comp_name}_envelope.csv")
        steps_csv = os.path.join(output_dir, f"{comp_name}_steps.csv")
        x_range = data.get('x_range', '?')
        plot_compartment(ax, env_csv, steps_csv, comp_name, x_range, unit_z)

    fig.tight_layout()
    out_png = os.path.join(output_dir, "all_compartments.png")
    fig.savefig(out_png, dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f"汇总图片已保存: {out_png}")

    for comp_name, data in results.items():
        if not data.get('steps'):
            continue
        fig, ax = plt.subplots(figsize=(12, 8))
        env_csv = os.path.join(output_dir, f"{comp_name}_envelope.csv")
        steps_csv = os.path.join(output_dir, f"{comp_name}_steps.csv")
        plot_compartment(ax, env_csv, steps_csv, comp_name, data.get('x_range', '?'), unit_z)
        png = os.path.join(output_dir, f"{comp_name}_plot.png")
        fig.savefig(png, dpi=150, bbox_inches='tight')
        plt.close(fig)
        print(f"  {comp_name} -> {png}")


if __name__ == "__main__":
    main()
