"""
台阶结构生成模块
根据舱段包络线，生成满足避让距离和步长约束的台阶结构。
"""

import numpy as np


def _min_dist_to_polyline(point, polyline):
    """
    计算二维点到折线（polyline）的最小距离。
    使用向量化运算以提升性能。

    参数:
        point    : (2,) 数组，[Y, Z]
        polyline : (N, 2) 数组，折线顶点 [[Y0,Z0], [Y1,Z1], ...]
    返回:
        最小距离 (float)
    """
    p = np.asarray(point)
    a = polyline[:-1]
    b = polyline[1:]
    ab = b - a
    ap = p - a

    len_sq = np.sum(ab * ab, axis=1)
    safe_len = np.maximum(len_sq, 1e-12)
    t = np.clip(np.sum(ap * ab, axis=1) / safe_len, 0, 1)

    closest = a + t[:, np.newaxis] * ab
    dists = np.sqrt(np.sum((p - closest) ** 2, axis=1))
    return float(np.min(dists))


def _step_clearances(y2, z, unit_z, hull_polyline):
    """返回台阶外侧关键点到包络线的距离。"""
    samples = {
        'outer_bottom': np.array([y2, z]),
        'outer_mid': np.array([y2, z + unit_z * 0.5]),
        'outer_top': np.array([y2, z + unit_z]),
    }

    clearances = {}
    for name, pt in samples.items():
        clearances[name] = {
            'Y': float(pt[0]),
            'Z': float(pt[1]),
            'distance': _min_dist_to_polyline(pt, hull_polyline),
        }

    clearances['min'] = min(item['distance'] for item in clearances.values())
    return clearances


def _make_step(z, y2, unit_z, hull_polyline):
    """构造台阶记录，并附带关键点避让距离。"""
    return {
        'Z': float(z),
        'Y1': 0.0,
        'Y2': float(y2),
        'clearances': _step_clearances(y2, z, unit_z, hull_polyline),
    }


def _check_clearance(y2, z, unit_z, hull_polyline, min_clearance):
    """
    检查台阶在 (y2, z) 处的所有关键角点是否满足避让距离。
    检查点包括：
      - 凸角 (y2, z)        : 台阶底部外侧角点
      - 凹角 (y2, z+unit_z) : 台阶顶部与下一级台阶交界处
      - 竖直边中点          : 立面中间位置
    """
    clearances = _step_clearances(y2, z, unit_z, hull_polyline)
    return clearances['min'] >= min_clearance


def generate_steps(envelope_z, envelope_y,
                   z_start, z_second,
                   unit_z, unit_y,
                   min_clearance=1000,
                   y_start=None, safe_y_limit=None,
                   z_max=None):
    """
    生成舱段台阶结构。

    台阶从 z_start 起始，沿 Z 轴以 unit_z 步长向上逐级构建。
    第一段 Y2 取 y_start，之后 Y2 从 y_start 起按 unit_y 累加取候选值，
    每一层选择当前满足约束的最大候选值，尽量贴合外壳包络线，
    同时保证所有角点到外壳线的最小距离 >= min_clearance。

    参数:
        envelope_z    : 包络线 Z 坐标数组（升序）
        envelope_y    : 包络线 Y 坐标数组（与 envelope_z 一一对应）
        z_start       : 起始 Z 高度 (mm)
        unit_z        : Z 方向单位台阶高度 (mm)
        unit_y        : Y 方向单位台阶宽度 (mm)
        min_clearance : 最小避让距离 (mm)，默认 1000
        y_start       : 指定 safe_y_limit 时，Y2 的起始值
        safe_y_limit  : 全局 Y 上限；传入后 Y2 从 y_start 开始按 unit_y 逐级累加
        z_max         : 手动最高 Z；None 表示使用包络线最高 Z

    返回:
        steps : 列表，每个元素为 {'Z': float, 'Y1': float, 'Y2': float}
    """
    hull_polyline = np.column_stack([envelope_y, envelope_z])

    envelope_z_max = float(envelope_z[-1])
    effective_z_max = envelope_z_max if z_max is None else min(float(z_max), envelope_z_max)
    if effective_z_max <= z_start:
        raise ValueError(
            f"Z_MAX 无效: effective_z_max={effective_z_max:.2f} <= Z_START={z_start:.2f}"
        )

    steps = []
    z = z_start

    if safe_y_limit is not None:
        if y_start is None:
            raise ValueError("使用 safe_y_limit 时必须提供 y_start")

        y_start = float(y_start)
        safe_y_limit = float(safe_y_limit)
        if y_start > safe_y_limit:
            return steps

        started = False
        prev_y2 = None


        layer = 0
        while z + unit_z <= effective_z_max:
            if layer == 0 and z == z_start:
                tmp_unitz = z_second - z_start
            else:
                tmp_unitz = unit_z
            check_z = [z, z + tmp_unitz * 0.5, z + tmp_unitz]
            hull_y_limit = min(float(np.interp(cz, envelope_z, envelope_y)) for cz in check_z)
            candidate_limit = min(hull_y_limit - min_clearance, safe_y_limit)
            # candidate_limit = safe_y_limit


            chosen_y2 = None

        
            max_m = int(np.floor((candidate_limit - y_start) / unit_y))
            candidates = []

            print('curz')
            print(z, z + tmp_unitz)
            print('y_candidates')
            if max_m >= 0:
                candidates.extend(y_start + m * unit_y for m in range(0, max_m + 1))
            print(safe_y_limit, candidate_limit)
            print(candidates)

            # 防止有候选y值距离内舱壁太近
            if len(candidates) != 0 and safe_y_limit - candidates[-1] < unit_y:
                candidates.pop()

            
            # 是否可能贴到内舱壁
            if safe_y_limit <= candidate_limit + 1e-9:
            # if True:

                candidates.append(safe_y_limit)
                if layer == 0 and z == z_start:
                    candidates.pop()
            # if max_m >= 0:
            #     candidates.extend(y_start + m * unit_y for m in range(max_m, -1, -1))

            candidates.reverse()
            
            print(candidates)

            # if safe_y_limit - candidates[-1] < unit_y:
            #     candidates.pop()
            #     candidates.append(safe_y_limit)


            seen = set()
            for candidate_y2 in candidates:
                key = round(candidate_y2, 9)
                if key in seen:
                    continue
                seen.add(key)
                if candidate_y2 > candidate_limit + 1e-9:
                    continue
                if started and candidate_y2 < prev_y2 - 1e-9:
                    break
                if _check_clearance(candidate_y2, z, tmp_unitz, hull_polyline, min_clearance):
                    chosen_y2 = candidate_y2
                    break

            if chosen_y2 is None:
                if not started:
                    z += tmp_unitz
                    continue
                break

            steps.append(_make_step(z, chosen_y2, tmp_unitz, hull_polyline))
            started = True
            prev_y2 = chosen_y2

            z += tmp_unitz
            layer += 1


        # print('steppppppppppppppppppppp')
        # print(steps)
        return steps

    # while z + unit_z <= effective_z_max:
    #     hull_y_curr = float(np.interp(z, envelope_z, envelope_y))
    #     hull_y_next = float(np.interp(z + unit_z, envelope_z, envelope_y))

    #     safe_y = min(hull_y_curr, hull_y_next)
    #     if safe_y <= min_clearance:
    #         z += unit_z
    #         continue

    #     y2 = int((safe_y - min_clearance) / unit_y) * unit_y

    #     while y2 > 0:
    #         if _check_clearance(y2, z, unit_z, hull_polyline, min_clearance):
    #             break
    #         y2 -= unit_y

    #     if y2 > 0:
    #         steps.append(_make_step(z, y2, unit_z, hull_polyline))

    #     z += unit_z

    return steps


def steps_to_outline(steps, unit_z):
    """
    将台阶列表转换为可绘制的台阶轮廓折线。
    返回 (outline_y, outline_z) 两个列表，可直接用于绑定 matplotlib plot。

    轮廓按以下顺序描绘：
      (0, Z_1) -> (Y2_1, Z_1) -> (Y2_1, Z_2) -> (Y2_2, Z_2) -> ... -> (0, Z_top)
    """
    steps = [s for s in steps if s['Y2'] > 0]
    if not steps:
        return [], []

    oy, oz = [0], [steps[0]['Z']]

    for i, s in enumerate(steps):
        oy.append(s['Y2'])
        oz.append(s['Z'])
        next_z = steps[i + 1]['Z'] if i + 1 < len(steps) else s['Z'] + unit_z
        oy.append(s['Y2'])
        oz.append(next_z)

    return oy, oz
