"""由方案参数推出 Y / Z / X 候选位置（纯计算，不依赖 OCC 和 Qt）。

- y_candidates：纵桁/面板 Y 与纵骨 Y
- z_candidates：平台/面板 Z 与纵骨 Z
- x_candidates：底部与顶部强框 X
"""
import json
import os

from multiplan.cargo.layout.hull_breadth import resolve_hull_half_breadth


def y_candidates(json_path):
    """返回 (y_list 纵桁/面板 Y, 纵骨 Y)。"""
    with open(json_path, 'r', encoding='utf-8') as f:
        json_data = json.load(f)

    y_list = json_data['y_list']

    # 2026-12-04：纵骨布置改为“区间等分”。
    # 旧逻辑按 1.2_纵骨间距1 逐段累加，内壳面 Y 随双壳宽度变化
    # （如 2400/2450 切换）时无法保证等分。
    # 新逻辑把每个相邻 y_list 区间按“均分数量”等分。
    # 注意：区间首尾（y_list 本身代表的面板/壳面）不布筋，
    # 只取区间内部点，否则这些点会被当成独立筋链，
    # 在 extend/rebuild 阶段因端点不在面边界上而报错。
    def _division_count(key, default=3):
        try:
            count = int(json_data.get(key, default))
        except (TypeError, ValueError):
            count = default
        return max(count, 1)

    def _append_equal_points(result, start, end, count):
        """只追加 (start, end) 区间内部等分点，不含两端。"""
        interval = float(end) - float(start)
        if interval <= 0 or count <= 1:
            return
        step = interval / count
        for k in range(1, count):
            result.append(round(float(start) + step * k, 6))

    y_division_count = _division_count('1.2_纵骨间距1_均分数量')
    # 内壳面 -> 船壳 这一双壳区间单独等分，用 3.3 的均分数量。
    # custom_rules 里 3.3_纵骨间距1 = int(0.7_双壳宽度 / 均分数量)，
    # 口径一致，双壳宽度变化时会自动跟随。
    double_skin_count = _division_count('3.3_纵骨间距1_均分数量')

    res = []
    for i in range(len(y_list) - 1):
        _append_equal_points(
            res, y_list[i], y_list[i + 1], y_division_count
        )

    # y_list 末项是内壳面，船壳面在内壳面外侧一个双壳宽度处。
    # 该区间单独等分（用 3.3 的均分数量），并只取内部点：
    # 内壳面和船壳面本身都不布筋，筋只出现在两者之间。
    double_skin_width = float(json_data.get('0.7_双壳宽度', 0) or 0)
    if double_skin_width > 0:
        inner_shell_y = float(y_list[-1])

        # 船壳半宽不能写死，也不能假设「末项 + 双壳宽度」就是船壳：
        # 换船后末项含义可能变化。统一交给 hull_params 解析：
        # 方案显式半船宽 -> 该方案配置表型宽 -> steps_result.max_y。
        # 注意必须按「当前方案自己的配置表」取值，
        # 不能用全局 steps_result.json（它会被上一次运行的船覆盖）。
        hull_half = resolve_hull_half_breadth(json_data, json_path)
        if hull_half is not None and abs(
                hull_half - inner_shell_y - double_skin_width) > 50.0:
            # 解析出的半船宽与「末项 + 双壳宽度」不一致，
            # 顺序以几何关系为准：内壳面 = 半船宽 - 双壳宽度。
            print(
                "提示：半船宽 %g 与末项 %g + 双壳宽度 %g 不一致，"
                "按半船宽计算内壳面" % (
                    hull_half, inner_shell_y, double_skin_width))
            inner_shell_y = hull_half - double_skin_width

        if inner_shell_y > float(y_list[-1]) + 50.0:
            print(
                "警告：按半船宽算出的内壳面 %g 比 y_list 末项 %g "
                "更靠外，跳过内壳-船壳段补筋"
                % (inner_shell_y, float(y_list[-1]))
            )
        else:
            shell_y = inner_shell_y + double_skin_width
            _append_equal_points(
                res,
                inner_shell_y,
                shell_y,
                double_skin_count,
            )

    res = sorted(res)

    return y_list, res


def z_candidates(json_path):
    """返回 (z_list 平台/面板 Z, 纵骨 Z)。"""
    with open(json_path, 'r', encoding='utf-8') as f:
        json_data = json.load(f)

    z_list = json_data['z_list']


    # print(z_list)
    mdk = json_data['0.3_主甲板高度']
    pf4 = json_data['0.6_4平台高度']
    pf2 = json_data['3.1_2平台高度']
    pf3 = json_data['3.2_3平台高度']


    z_list = [0] + z_list + [mdk]

    # 四平台往下
    delta1 = json_data['1.3_纵骨间距2（水密）']
    delta_list1 = json_data['1.3_纵骨间距2（水密）_数值列表']
    # 二四平台之间
    delta2 = json_data['3.4_纵骨间距2']
    delta_list2 = json_data['3.4_纵骨间距2_数值列表']
    # 二平台、二平台+1之间(标箱可能为二平台、二平台+2之间)
    if pf2 == z_list[-4]:
        delta_list3 = json_data['4.3_纵骨间距2_数值列表']
    else:
        delta_list3 = json_data['4.3_纵骨间距2_数值列表']+json_data['4.3_纵骨间距2_数值列表']
    # 二平台+1、二平台+2之间(标箱可能为二平台+2、二平台+3之间)
    delta_list4 = json_data['4.3_纵骨间距2_1_数值列表']
    # 二平台+2往上
    # delta5 = json_data['4.3_纵骨间距2_2'] 暫時取消
    delta5 = json_data['5.7_横向抗扭箱水平骨材间距']



    res = []

    for i, z in enumerate(z_list):

        if i != 0 and z - res[-1] < 10:
            res.pop()
        # res.append(z)


        if i == 0:
            delta = delta1
            #　print(z_list[i])
        elif z_list[i] >= pf4 and z_list[i] < pf2:
            delta = delta2
            # print(z_list[i])
        elif z_list[i] == pf2:
            delta = delta_list3
            # print(z_list[i])
        else:
            delta = delta_list4
            # print(z_list[i])
        # elif z_list[i-1] == pf2:
        #     # delta = delta_list4 + [delta5]
        #     delta = delta_list4
            # print(z_list[i])
        # elif z_list[i-2] == pf2:
        #     delta = delta5
        # elif i == len(z_list) - 1:
        #     break

        if type(delta) == int:
            nextz = z_list[i+1]
            tmpz = z_list[i]
            while tmpz < nextz - 10:
                tmpz += delta
                res.append(tmpz)
                # print(z_list[i],res)
        else:
            tmpz = z_list[i]
            for d in delta:
                tmpz += d
                res.append(tmpz)
                # print(z_list[i],res)
    res = sorted(list(res))
    while res[-1] > json_data['0.2_舱口围甲板高度'] - json_data['5.6_横向抗扭箱高度']:
        res.pop()
    res.append(json_data['0.2_舱口围甲板高度'] - json_data['5.6_横向抗扭箱高度'] + delta5)
    while res[-1] + delta5 < json_data['0.2_舱口围甲板高度']:
        res.append(res[-1] + delta5)
    res = sorted(list(res))


    return z_list, res


def x_candidates(json_path, x_list_path=os.path.join('data', 'x_list.json')):
    """返回 (底部强框 X（含舱壁）, 顶部强框 X（不含舱壁）)。x_list_path 是预处理写出的舱段列表。"""
    with open(json_path, 'r', encoding='utf-8') as f:
        json_data = json.load(f)

    with open(x_list_path, 'r', encoding='utf-8') as f:
        x_lists = json.load(f)

    segs_1_1 = json_data['1.1_强框间距_分段列表']
    segs_4_1 = json_data['4.1_肋板间距_分段列表']

    bottom_xlist = []

    for seg, x_list in zip(segs_1_1, x_lists):
        bottom_xlist.append(x_list[0])
        delta_list = seg['数值列表']

        for i, delta in enumerate(delta_list):
            bottom_xlist.append(bottom_xlist[-1] + delta)
            # print(delta)
        if x_list[1] - bottom_xlist[-1] < 10:
            bottom_xlist.pop()
        bottom_xlist.append(x_list[1])



    top_xlist = []

    for seg, x_list in zip(segs_4_1, x_lists):
        top_xlist.append(x_list[0])
        delta_list = seg['数值列表']

        for i, delta in enumerate(delta_list):
            top_xlist.append(top_xlist[-1] + delta)

        if x_list[1] - top_xlist[-1] < 10:
            top_xlist.pop()
        top_xlist.append(x_list[1])

    top_xlist = top_xlist[1:]

    return bottom_xlist, top_xlist
