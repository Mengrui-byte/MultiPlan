import pandas as pd
import json
import os
import re


def read_xlsx(file_name):
    # =================== 配置文件路径 ===================
    data_root = 'data'
    file_path = os.fspath(file_name)  # GUI 界面“0.10 舱壁位置”传入的运行时文件路径

    # =================== 读取 Excel ===================
    df = pd.read_excel(file_path, sheet_name = "货舱区主船体", header=None, usecols=[0, 1, 2, 3])
    df.columns = ['type', 'From', 'To', 'x_split']

    # =================== 初始化 ===================
    FR_info = []          # 存储所有段信息
    raw_x_sum = df.iloc[3,3]
    import re
    match = re.search(
        r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)",
        str(raw_x_sum).replace(",", "")
    )
    X_sum = float(match.group())# 初始前缀和：FR0 到 FR99 的长度


    # =================== 处理每一行（跳过第一行说明） ===================
    for idx, row in df.iterrows():
        if idx < 4:
            continue  # 跳过第一行说明

        fr_type = str(row['type']).strip()
        fr_from_str = str(row['From']).strip()
        fr_to_str = str(row['To']).strip()
        try:
            x_split = float(row['x_split'])
        except:
            raise ValueError(f"肋距解析失败: {row['x_split']}")

        # 提取 FR 编号数字
        try:
            fr1 = int(fr_from_str.replace('FR', '').strip())
            fr2 = int(fr_to_str.replace('FR', '').strip())
        except Exception as e:
            raise ValueError(f"无法解析FR编号: {fr_from_str} 或 {fr_to_str}") from e

        # 构建当前段信息（X_sum 是本段起始X坐标）
        segment = {
            "type": fr_type,
            "FRX1": fr1,
            "FRX2": fr2,
            "X_sum": round(X_sum, 1),   # 当前段起始位置
            "x_split": x_split
        }
        FR_info.append(segment)

        # 更新前缀和：当前段总长度 = 间距 × 肋骨数量（FR段数）
        segment_length = x_split * (fr2 - fr1)
        X_sum += segment_length

    # =================== 输出结果 ===================
    print("\n✅ FR_info 数据（按顺序）：\n")
    print(f"{'#':<3} {'Type':<6} {'From':<6} {'To':<6} {'X_start (mm)':<12} {'Spacing':<8}")
    print("-" * 50)
    for i, seg in enumerate(FR_info):
        print(f"{i+1:<3} {seg['type']:<6} FR{seg['FRX1']:<4} FR{seg['FRX2']:<4} {seg['X_sum']:<12,.0f} {seg['x_split']:<8}")

    # =================== （可选）保存为 JSON ===================
    with open(os.path.join(data_root, 'FR_info.json'), 'w', encoding='utf-8') as f:
        json.dump(FR_info, f, indent=2, ensure_ascii=False)
    print(f"\n📁 数据已保存到 FR_info.json")
    print(f"📊 总共处理 {len(FR_info)} 段")

    # =================== 第二阶段：读取 H 列的顶部强框 FR 编号，并匹配计算 X 坐标 ===================
    print("\n" + "="*60)
    print("🔍 开始处理顶部强框点（H列，第5行起）")
    print("="*60)

    # 读取 H 列（索引7），从第5行开始（skiprows=4）
    try:
        df_top_fr = pd.read_excel(file_path, header=None, usecols=[7], skiprows=4)
        df_top_fr.dropna(inplace=True)  # 去掉空行
        fr_cells = df_top_fr.iloc[:, 0].astype(str).str.strip().tolist()
    except Exception as e:
        print(f"❌ 读取 H 列失败: {e}")
        exit()

    # 存储顶部强框点
    FR_info_top_points = []

    # 正则提取 FR 后的数字
    import re

    for i, cell in enumerate(fr_cells):
        if cell == 'nan' or not cell:
            continue

        # 提取 FR 后的数字，如 FR353 → 353
        match = re.search(r'FR(\d+)', cell, re.IGNORECASE)
        if not match:
            print(f"⚠️ 无法解析 FR 编号 (行 {i+5}): {cell} → 跳过")
            continue

        try:
            frx = int(match.group(1))
        except:
            print(f"❌ 数字解析失败: {match.group(1)}")
            continue

        # 查找 frx 属于哪个段：FRX1 <= frx < FRX2
        found = False
        for seg in FR_info:
            fr1 = seg["FRX1"]
            fr2 = seg["FRX2"]
            if fr1 <= frx < fr2:
                # 计算 X 坐标
                x_pos = seg["X_sum"] + (frx - fr1) * seg["x_split"]
                x_pos = round(x_pos, 1)

                point = {
                    "type": "顶部强框",
                    "FRX": frx,
                    "X_sum": x_pos,
                    "located_in": {
                        "type": seg["type"],
                        "FRX1": fr1,
                        "FRX2": fr2,
                        "x_split": seg["x_split"]
                    }
                }
                FR_info_top_points.append(point)
                print(f"✅ FR{frx} → X = {x_pos:,.0f} mm (位于 {seg['type']} FR{fr1}-FR{fr2})")
                found = True
                break

        if not found:
            print(f"❌ FR{frx} 未匹配到任何底部段（可能超出范围）")
        with open(os.path.join(data_root, 'FR_info_top.json'), 'w', encoding='utf-8') as f:
            json.dump(FR_info_top_points, f, indent=2, ensure_ascii=False)
        print(f"\n📁 数据已保存到 FR_info_top.json")
        print(f"📊 总共处理 {len(FR_info_top_points)} 段")

        # =================== 第三阶段：读取 K列(Y) 和 N列(Z)，从第4行开始 ===================
        print("\n" + "="*60)
        print("🔍 开始处理 Y 和 Z 坐标（K列和N列，第4行起）")
        print("="*60)

        try:
            # 读取 K列 (索引10) 和 N列 (索引13)，跳过前3行（第1~3行），从第4行开始
            df_yz = pd.read_excel(
                file_path,
                header=None,
                usecols=[10, 13],  # K列=索引10, N列=索引13
                skiprows=3         # 跳过前3行，从第4行开始
            )
            df_yz.columns = ['Y', 'Z']

            # 去掉全空行
            df_yz.dropna(how='all', inplace=True)

            # 提取 Y 和 Z 列，转为 Python 列表，跳过 NaN
            Y_list = df_yz['Y'].dropna().tolist()
            Z_list = df_yz['Z'].dropna().tolist()

            print(f"✅ 成功读取 Y_list，共 {len(Y_list)} 个值")
            print(f"✅ 成功读取 Z_list，共 {len(Z_list)} 个值")

        except Exception as e:
            print(f"❌ 读取 K/N 列失败: {e}")
            Y_list = []
            Z_list = []
        # =================== 保存 Y_list 和 Z_list 到 JSON ===================
        yz_data = {
            "Y_list": Y_list,
            "Z_list": Z_list
        }

        try:
            with open(os.path.join(data_root, 'YZ_coordinates.json'), 'w', encoding='utf-8') as f:
                json.dump(yz_data, f, indent=2, ensure_ascii=False)
            print(f"📁 Y 和 Z 数据已保存到 YZ_coordinates.json")
        except Exception as e:
            print(f"❌ 保存 YZ 数据失败: {e}")


def get_xlist_for_stage0():

    data_root = 'data'
    FR_json = os.path.join(data_root, 'FR_info.json')

    with open(FR_json, 'r', encoding='utf-8') as f:
        fr_data = json.load(f)


    start_x = fr_data[0]['X_sum'] - (fr_data[0]['FRX2'] - fr_data[0]['FRX1']) * fr_data[0]['x_split']
    end_x = fr_data[-1]['X_sum']
    fr_data = fr_data[1:-1]


    cangbi_pair = [[fr_data[id]["X_sum"], fr_data[id+1]["X_sum"]] for id, item in enumerate(fr_data) if item["type"] in ("舱壁", "水密舱壁")]
    cangbi_pair = [[start_x, start_x]] + cangbi_pair + [[end_x, end_x]]


    cangshi_xlist = []
    for i in range(1, len(cangbi_pair)):
        cangshi_xlist.append([cangbi_pair[i-1][-1], cangbi_pair[i][0]])

    # print(cangshi_xlist)


    output_xlist_json = os.path.join(data_root, 'x_list.json')
    with open(output_xlist_json, 'w', encoding='utf-8') as f:
        json.dump(cangshi_xlist, f, ensure_ascii=False, indent=4)
