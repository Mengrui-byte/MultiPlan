import json
import os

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



