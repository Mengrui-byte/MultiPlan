import json

def remove_duplicate_sections(sections):
    """
    去除 sections 中重复的字典元素，保持顺序
    """
    unique = []
    seen = set()
    for sec in sections:
        # 将字典转为不可变的 tuple，用于哈希
        key = tuple(sorted(sec.items()))
        if key not in seen:
            seen.add(key)
            unique.append(sec)
    return unique

def build_json_list_1(input_json_path, output_json_path, y_max):
    # 读取原始 JSON 文件
    with open(input_json_path, 'r', encoding='utf-8') as f:
        data = json.load(f)

    # 提取所有 compartment 并按索引排序：compartment_1, compartment_2, ...
    compartments = sorted(data.items(), key=lambda x: int(x[0].split('_')[1]))
    compartments = [item[1] for item in compartments]  # 只保留值

    json_list_1 = []

    # 遍历相邻两个 compartment (i 和 i+1)
    for i in range(len(compartments) - 1):
        c1 = compartments[i]      # 当前 compartment
        c2 = compartments[i+1]    # 下一个 compartment

        # 构建 Z -> Y2 映射
        c1_z_map = {step["Z"]: step["Y1"] for step in c1["steps"]}
        c2_z_map = {step["Z"]: step["Y1"] for step in c2["steps"]}

        # 所有唯一的 Z 值（并集），排序
        all_z = sorted(set(c1_z_map.keys()) | set(c2_z_map.keys()))

        sections = []
        for z in all_z:
            # 获取 c2（下一个 compartment）中该 Z 对应的 Y2
            y1_val = c1_z_map.get(z, None)
            y2_val = c2_z_map.get(z, None)

            # TODO
            if y1_val == y_max:  # 内殼
                y1_val = None
            if y2_val == y_max:
                y2_val = None

            if y1_val != None or y2_val != None:

                section = {"z": z}
                section["y1"] = y1_val
                section["y2"] = y2_val


            sections.append(section)

        # 只有当 sections 非空时才添加到结果中
        if sections:
            sections = remove_duplicate_sections(sections)
            json_list_1.append({
                "group_index": 2 * i + 1,
                "yz_x": [c1["x_range"][1], c2["x_range"][0]],
                "sections": sections
            })

    # 写入输出文件

    with open(output_json_path, 'w', encoding='utf-8') as f:
        json.dump(json_list_1, f, indent=2, ensure_ascii=False)

    print(f"已生成 {len(json_list_1)} 组数据，保存至 {output_json_path}")


if __name__ == "__main__":
    build_json_list_1(r"C:\Users\weichang\Desktop\多方案GUI_v5\data\stepinfo\steps_result.json", "dk2_sections.json", 21300)
