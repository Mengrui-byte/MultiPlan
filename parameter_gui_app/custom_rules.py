import json
import os
from typing import Any, Dict, Optional


def calculate_initial_param_values(
    data: Dict[str, Any],
    x_list_count: Optional[int] = None,
) -> Dict[str, Any]:
    """业务计算初始化入口。

    在这里返回需要自动写回表格的字段。默认不改任何参数。
    支持的 key 包括：
    - 参数 key，例如 "3.1_2平台高度"
    - 参数 key + "_均分数量"
    - 参数 key + "_数值列表"
    - 参数 key + "_分段列表"
    """

    # print('计算参数')

    if data['1.2_纵骨间距1_数值列表'] == None or len(data['1.2_纵骨间距1_数值列表']) != data['1.2_纵骨间距1_均分数量']:
        data['1.2_纵骨间距1'] = int(data['0.9_纵桁间距'] / data['1.2_纵骨间距1_均分数量'])
        data['1.2_纵骨间距1_数值列表'] = [data['1.2_纵骨间距1']] * data['1.2_纵骨间距1_均分数量']

    if data['1.3_纵骨间距2（水密）_数值列表'] == None or len(data['1.3_纵骨间距2（水密）_数值列表']) != data['1.3_纵骨间距2（水密）_均分数量']:
        data['1.3_纵骨间距2（水密）'] = int(data['0.5_双层底高度'] / data['1.3_纵骨间距2（水密）_均分数量'])
        data['1.3_纵骨间距2（水密）_数值列表'] = [data['1.3_纵骨间距2（水密）']] * data['1.3_纵骨间距2（水密）_均分数量']

    if data['1.4_纵骨间距2（非水密）_数值列表'] == None or len(data['1.4_纵骨间距2（非水密）_数值列表']) != data['1.4_纵骨间距2（非水密）_均分数量']:
        data['1.4_纵骨间距2（非水密）'] = int(data['0.5_双层底高度'] / data['1.4_纵骨间距2（非水密）_均分数量'])
        data['1.4_纵骨间距2（非水密）_数值列表'] = [data['1.4_纵骨间距2（非水密）']] * data['1.4_纵骨间距2（非水密）_均分数量']

    data['2.1_管弄宽度'] = data['0.8_第一个纵桁'] * 2

    if x_list_count is not None:
        data['2.3_纵骨间距1'] = int(data['2.1_管弄宽度'] / (2 * data['2.3_纵骨间距1_均分数量']))
        data['2.3_纵骨间距1_数值列表'] = [data['2.3_纵骨间距1']] * data['2.3_纵骨间距1_均分数量']

    elif data['2.3_纵骨间距1_数值列表'] == None or len(data['2.3_纵骨间距1_数值列表']) != data['2.3_纵骨间距1_均分数量']:
        data['2.3_纵骨间距1'] = int(data['2.1_管弄宽度'] / (2 * data['2.3_纵骨间距1_均分数量']))
        data['2.3_纵骨间距1_数值列表'] = [data['2.3_纵骨间距1']] * data['2.3_纵骨间距1_均分数量'] 

    if data['2.4_纵骨间距2（水密）_数值列表'] == None or len(data['2.4_纵骨间距2（水密）_数值列表']) != data['2.4_纵骨间距2（水密）_均分数量']:
        data['2.4_纵骨间距2（水密）'] = int(data['0.5_双层底高度'] / data['2.4_纵骨间距2（水密）_均分数量'])
        data['2.4_纵骨间距2（水密）_数值列表'] = [data['2.4_纵骨间距2（水密）']] * data['2.4_纵骨间距2（水密）_均分数量']

    if data['2.5_纵骨间距2（非水密）_数值列表'] == None or len(data['2.5_纵骨间距2（非水密）_数值列表']) != data['2.5_纵骨间距2（非水密）_均分数量']:
        data['2.5_纵骨间距2（非水密）'] = int(data['0.5_双层底高度'] / data['2.5_纵骨间距2（非水密）_均分数量'])
        data['2.5_纵骨间距2（非水密）_数值列表'] = [data['2.5_纵骨间距2（非水密）']] * data['2.5_纵骨间距2（非水密）_均分数量'] 

    # if data['3.3_纵骨间距1_数值列表'] == None or len(data['3.3_纵骨间距1_数值列表']) != data['3.3_纵骨间距1_均分数量']:
    data['3.3_纵骨间距1'] = int(data['0.7_双壳宽度'] / data['3.3_纵骨间距1_均分数量'])
    # print(data['0.7_双壳宽度'],data['3.3_纵骨间距1_均分数量'])
    # import time
    # time.sleep(1000)
    data['3.3_纵骨间距1_数值列表'] = [data['3.3_纵骨间距1']] * data['3.3_纵骨间距1_均分数量'] 


    def collect_yz_list():
        data_root = 'data'
        step_json = os.path.join(data_root, 'stepinfo\steps_result.json')
        # print(step_json)

        y_list = set()
        z_list = set()

        if os.path.exists(step_json):
            with open(step_json, 'r', encoding='utf-8') as f:
                step_results = json.load(f)

            for id, comp_info in step_results.items():
                
                for step in comp_info['steps']:
                    # print(step)
                    z_list.add(step['Z'])
                    y_list.add(step['Y1'])
                    y_list.add(step['Y2'])

            z_list = sorted(list(z_list))
            y_list = sorted(list(y_list))

            return z_list, y_list
    
    z_list, y_list = collect_yz_list()


    data['5.2_垂直桁间距'] = data['0.9_纵桁间距'] * data["5.2_垂直桁间距_均分数量"]
    data['5.3_水平桁间距'] =  (2895 if data['0.1_集装箱布置'] == '高箱' else 2592) * data["5.3_水平桁间距_均分数量"] 


    # print(z_list, y_list)
    # [2380.0, 5195.0, 8090.0, 10985.0, 13880.0, 16775.0, 19670.0, 22565.0, 25460.0] 
    # [0.0, 2730.0, 5250.0, 7770.0, 10290.0, 12810.0, 15330.0, 17850.0, 20370.0, 23100.0]


    if z_list != None:

        data['z_list'] = z_list
        data['y_list'] = y_list


        # TODO
        # 稳定获取几平台的方式
        data['3.1_2平台高度'] = z_list[7]
        data['3.2_3平台高度'] = z_list[4]

        if data['3.4_纵骨间距2_数值列表'] == None or len(data['3.4_纵骨间距2_数值列表']) != data['3.4_纵骨间距2_均分数量']:
            data['3.4_纵骨间距2'] = int((data['3.2_3平台高度'] - data['0.6_4平台高度']) / (data['3.4_纵骨间距2_均分数量'] * 3))
            data['3.4_纵骨间距2_数值列表'] = [data['3.4_纵骨间距2']] * data['3.4_纵骨间距2_均分数量'] 

        if data['4.3_纵骨间距2_数值列表'] == None or len(data['4.3_纵骨间距2_数值列表']) != data['4.3_纵骨间距2_均分数量']:
            data['4.3_纵骨间距2'] = int((z_list[8] - z_list[7]) / data['4.3_纵骨间距2_均分数量'])
            data['4.3_纵骨间距2_数值列表'] = [data['4.3_纵骨间距2']] * data['4.3_纵骨间距2_均分数量'] 

        if data['4.3_纵骨间距2_1_数值列表'] == None or len(data['4.3_纵骨间距2_1_数值列表']) != data['4.3_纵骨间距2_1_均分数量']:
            data['4.3_纵骨间距2_1'] = int((z_list[9] - z_list[8]) / data['4.3_纵骨间距2_1_均分数量'])
            data['4.3_纵骨间距2_1_数值列表'] = [data['4.3_纵骨间距2_1']] * data['4.3_纵骨间距2_1_均分数量'] 

        if data['4.3_纵骨间距2_2'] == 0:
            data['4.3_纵骨间距2_2'] = int(data['0.3_主甲板高度'] - (z_list[-1]))

    data_root = 'data'
    x_list_path = os.path.join(data_root, 'x_list.json')

    with open(x_list_path, 'r', encoding='utf-8') as f:
        comps = json.load(f)

    segs_1_1 = data['1.1_强框间距_分段列表']

    for seg, comp in zip(segs_1_1, comps):
        # print(seg, comp)
        delta_x = comp[1] - comp[0]
        if seg['数值列表'] == None or len(seg['数值列表']) != seg['均分数量']:
            seg['参数值'] = int(delta_x / seg['均分数量'])
            seg['数值列表'] = [seg['参数值']] * seg['均分数量'] 


    segs_4_1 = data['4.1_肋板间距_分段列表']

    for seg, comp in zip(segs_4_1, comps):
        # print(seg, comp)
        delta_x = comp[1] - comp[0]
        if seg['数值列表'] == None or len(seg['数值列表']) != seg['均分数量']:
            seg['参数值'] = int(delta_x / seg['均分数量'])
            seg['数值列表'] = [seg['参数值']] * seg['均分数量'] 

    # TODO 4.1初始化

        
    # print('-'*50)
    # print('data in calculate_initial_param_values')
    # print(data)
    # print('-'*50)
    return data
