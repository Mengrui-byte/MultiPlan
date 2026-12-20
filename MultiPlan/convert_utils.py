
import json
from otherFunc.merge import merge_iges_files


def get_generateStepinfo_params(json_path):
    with open(json_path, 'r', encoding='UTF-8') as f:
        all_params = json.load(f)

    
    # 0 双层底高度
    params = {
        #0.1装箱布置
        'unit_z': 2895 if all_params['0.1_集装箱布置'] == '高箱' else 2592,
        #0.9纵桁间距
        'unit_y': all_params['0.9_纵桁间距'],
        # #0.8第一个纵桁
        'y_start': all_params['0.8_第一个纵桁'],
        # #0.6  4平台高度
        'z_second': all_params['0.6_4平台高度'],
        # 'y_start': 0,
        #0.5双层底高度
        'z_start': all_params['0.5_双层底高度'],
        #0.3主甲板高度
        'z_max': all_params['0.3_主甲板高度'],
        #0.7双壳宽度
        'deltay': all_params['0.7_双壳宽度'],
    }

    return params

def get_generate_innerY_params(json_path, bottom_xlist, top_xlist, y_max):

    with open(json_path, 'r', encoding='UTF-8') as f:
        all_params = json.load(f)

    import re 
    nums = re.findall(r'\d+', all_params["0.4_梁拱"])

    # 0 双层底高度
    params = {

        'maindeck_z': all_params['0.3_主甲板高度'] + float(nums[1])*((all_params["0.7_双壳宽度"])/(all_params["0.7_双壳宽度"] + y_max - float(nums[0]))),
        'pf4_z': all_params['0.6_4平台高度'],
        'pf3_z': all_params['3.2_3平台高度'],
        'pf2_z': all_params['3.1_2平台高度'],
        #3.4 纵骨间距2
        'lt2_3_4_list': all_params['3.4_纵骨间距2_数值列表'],
        #4.3a 纵骨间距2
        'lt2_4_3_list': all_params['4.3_纵骨间距2_数值列表'],
        #4.3b 纵骨间距2
        'lt21_4_3_list': all_params['4.3_纵骨间距2_1_数值列表'],
        'lt22_4_3': all_params['4.3_纵骨间距2_2'],
        'bottom_xlist': bottom_xlist,
        'top_xlist': top_xlist,
        'xstart':all_params['0.12_舱段起始位置'],
        'xend':all_params['0.13_舱段结束位置']

    }

    return params

def get_generateY_params(json_path, bottom_xlist, top_xlist, y_stiff_list,
                         water_tank_iges_path=None):
    with open(json_path, 'r', encoding='UTF-8') as f:
        all_params = json.load(f)

    
    # 0 双层底高度
    params = {
        # 0.5 双层底高度
        "Z_innerbottom": all_params['0.5_双层底高度'],
        
        # 1.3 纵骨间距2（水密）
        "lt_nums_1_3": all_params['1.3_纵骨间距2（水密）_均分数量'],
        "lt_spacing_1_3": all_params['1.3_纵骨间距2（水密）'],
        "lt_spacings_list_1_3": all_params['1.3_纵骨间距2（水密）_数值列表'],
        
        # 1.4 纵骨间距2（非水密）
        "lt_nums_1_4": all_params['1.4_纵骨间距2（非水密）_均分数量'],
        "lt_spacing_1_4": all_params['1.4_纵骨间距2（非水密）'],
        "lt_spacings_list_1_4": all_params['1.4_纵骨间距2（非水密）_数值列表'],
        
        # 2.4 纵骨间距2（水密）
        "lt_nums_2_4": all_params['2.4_纵骨间距2（水密）_均分数量'],
        "lt_spacing_2_4": all_params['2.4_纵骨间距2（水密）'],
        "lt_spacings_list_2_4": all_params['2.4_纵骨间距2（水密）_数值列表'],
        
        # 2.5 纵骨间距2（非水密）
        "lt_nums_2_5": all_params['2.5_纵骨间距2（非水密）_均分数量'],
        "lt_spacing_2_5": all_params['2.5_纵骨间距2（非水密）'],
        "lt_spacings_list_2_5": all_params['2.5_纵骨间距2（非水密）_数值列表'],

        'y_step': all_params['0.9_纵桁间距'],
        'z_step': 2895 if all_params['0.1_集装箱布置'] == '高箱' else 2592,

        'y_start': all_params['0.8_第一个纵桁'],
        'z_second': all_params['0.6_4平台高度'],
        'bottom_xlist': bottom_xlist,
        'top_xlist': top_xlist,
        'y_stiff_list': y_stiff_list,
        'xstart':all_params['0.12_舱段起始位置'],
        'xend':all_params['0.13_舱段结束位置'],
        'shape_iges_path': all_params['0.11_船壳文件位置'],
        'water_tank_iges_path': water_tank_iges_path
    }

    print(params)
    return params

def get_run_pipeline_params(json_path):
    with open(json_path, 'r', encoding='UTF-8') as f:
        all_params = json.load(f)

    
    # 0 双层底高度
    params = {
        # 0.5 双层底高度
        "z_bottom": all_params['0.5_双层底高度'],
    }

    return params

def mergeforx():
    # TODO
    igs_list = [
                'data/y_faces_refined.igs',
                'data/6_finez_test.igs',
                # 'data/neicangbi_2.igs'
            ]
    out_path = 'data/combined.igs'
    merge_iges_files(igs_list, out_path)

def mergeall():
    igs_list = [
                "data/hengcangbi.igs"
                "data/6_x_fr_top.igs"
                "data/5_x_fr_bottom.igs"
                "data/y_faces_refined.igs"
                "data/neicangbi.igs"
                "data/8_refined_z_faces.igs"
                "data/maindeck.igs"
                "data/hatch_coaming.igs"
                "data/combined.igs"]
    out_path = 'data/final_res.igs'
    merge_iges_files(igs_list, out_path)
