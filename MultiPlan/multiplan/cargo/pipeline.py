"""货舱生成流程（无界面依赖）。

两段：
- ``preprocess(scheme)``：读配置表 → 舱段 X（data/x_list.json）→ 台阶面（data/stepinfo/）。
- ``generate(json_path)``：舱室联动 → Y 平面/内舱壁 → Z 平面 → 主甲板 → 舱口围 → 内底
  → X 强框/横舱壁 → 顶盖 → 合并 finalship.igs。

各阶段之间仍通过 data/ 下的中间文件传递（与重构前一致），工作目录须为项目根 MultiPlan/。
进度通过 ``emit(str)`` 回调输出；界面层把它接到 Qt 信号上。
"""
import os
from typing import Callable


import pandas as pd
import json
from multiplan.cargo.stage_params import get_generate_innerY_params, get_generateStepinfo_params, get_generateY_params
# from generate_Y.generate_innerY import generate_innerY
from multiplan.cargo.geometry.steps_max_y import get_max_y
from multiplan.cargo.geometry.iges_merge import merge_iges_files

from multiplan.cargo.layout.config_sheet import read_xlsx, get_xlist_for_stage0
from multiplan.cargo.layout.step_sections import generate_stepinfo
# from generate_Y.generate_Y_331 import generate_y


from multiplan.cargo.y_planes.y_planes import generate_y
from multiplan.cargo.y_planes.inner_bulkhead import generate_innerY


from multiplan.cargo.x_frames.pipeline import run_pipeline as run_pipelineX
from multiplan.cargo.top_cover.pipeline import run_pipeline as run_pipelineZtopcover
from multiplan.cargo.z_planes.pipeline import run_pipeline as run_pipelineZ
from multiplan.cargo.z_planes.split_bottom import split
from multiplan.cargo.maindeck.pipeline import run_pipeline as run_pipelineZmaindeck
from multiplan.cargo.hatch_coaming.pipeline import run_pipeline as run_pipelineZhatch
from multiplan.cargo.inner_bottom.pipeline import run_pipeline as run_pipelineZinner
from multiplan.cargo.layout.section_filter import filter_yz_x_file
import time
import sys
import traceback
from pathlib import Path
import uuid
from multiplan.cargo.cabin.service import inspect_model, generate_model, build_gui_cabin_targets, generate_water_tank
from multiplan.cargo.layout.hull_breadth import resolve_hull_half_breadth
from multiplan.cargo.layout.candidates import x_candidates, y_candidates, z_candidates
from multiplan.paths import DATA_DIR, PROJECT_ROOT

Emit = Callable[[str], None]


def preprocess(scheme, emit: Emit = print) -> None:
    """计算舱壁位置和台阶面。scheme 为方案 JSON 的 dict。"""
    emit("正在根据输入计算舱壁位置和台阶面，预计50s")
    read_xlsx(scheme['0.10_舱壁位置'])
    get_xlist_for_stage0()

    params = {
        #0.1装箱布置
        'unit_z': 2895 if scheme['0.1_集装箱布置'] == '高箱' else 2592,
        #0.9纵桁间距
        'unit_y': scheme['0.9_纵桁间距'],
        # #0.8第一个纵桁
        'y_start': scheme['0.8_第一个纵桁'],
        # #0.6  4平台高度
        'z_second': scheme['0.6_4平台高度'],
        # 'y_start': 0,
        #0.5双层底高度
        'z_start': scheme['0.5_双层底高度'],
        #0.2_舱口围甲板高度
        'z_max': scheme['0.2_舱口围甲板高度'],
        #0.7双壳宽度
        'deltay': scheme['0.7_双壳宽度'],
        # 阈值所在文件位置
        'place': scheme['0.10_舱壁位置'],
        # 船壳igs所在位置
        "shape": scheme['0.11_船壳文件位置']
    }
    generate_stepinfo(**params)

    emit("已完成台阶面信息计算")


def generate_cabin(json_data, json_path, targets=None, emit: Emit = print):
    """按方案生成 0.14 舱室联动模型和 0.15 水舱；返回 (cabin.igs, water_tank.igs)。"""
    water_value = str(json_data.get("0.15_水舱文件位置") or "").strip()
    if not water_value:
        raise ValueError("请设置 0.15 水舱文件位置")
    water_source = (Path(json_path).resolve().parent / Path(water_value).expanduser()).resolve()
    if water_source.suffix.lower() not in {".igs", ".iges"}:
        raise ValueError("0.15 水舱文件必须为 .igs 或 .iges")
    if not water_source.is_file():
        raise FileNotFoundError(f"0.15 水舱文件不存在：{water_source}")

    source_value = str(json_data.get("0.14_舱室初始模型", "")).strip()
    if not source_value:
        raise ValueError("未提供 0.14_舱室初始模型，无法进行舱室几何联动")
    source = Path(source_value).expanduser()
    if not source.is_absolute():
        source = (Path(json_path).resolve().parent / source).resolve()
        if not source.exists():
            source = (PROJECT_ROOT / source_value).resolve()
    if not source.exists():
        raise FileNotFoundError(f"0.14 舱室初始模型不存在：{source}")

    model = inspect_model(source)
    # 双壳宽度对应“半船宽 − 双壳宽度”，半船宽优先从配置表型宽读取，
    # 读取不到时回退到 steps_result.json 的 max_y。
    hull_half_breadth = resolve_hull_half_breadth(json_data, json_path)
    if hull_half_breadth is not None:
        emit(f"舱室双壳宽度计算使用半船宽 {hull_half_breadth:g} mm")
    # 关键：以默认方案的原始坐标识别 0.14 中的对应平面，再把当前方案
    # 的目标坐标交给 v5 生成新舱室；不再依赖“可编辑平面按顺序排列”。
    automatic, mapping_log = build_gui_cabin_targets(
        model, json_data, hull_half_breadth=hull_half_breadth)
    changed = 0
    for message in mapping_log:
        print(f"舱室参数映射：{message}", flush=True)
        if '→' in message:
            changed += 1
            emit(f"舱室参数：{message}")
    if targets:
        automatic.update(targets)
    emit(
        f"舱室平面已按当前方案自动匹配：{changed} 个坐标更新"
        + (f"，另有 {len(targets)} 个手工 v5 目标覆盖" if targets else "")
    )

    output_dir = (DATA_DIR / "cabin_runs" /
                  f"cabin_{uuid.uuid4().hex[:8]}")
    output_dir.mkdir(parents=True, exist_ok=True)
    output = output_dir / "cabin.igs"
    parameters = generate_model(model, automatic, output,
                                output.with_suffix(".3docx"), allow_auto=True)
    water_reference = generate_water_tank(
        water_source, output_dir / "water_tank.igs", parameters["coordinate_constraints"])
    manifest = {
        "source": str(source),
        "source_sha256": model.source_sha256,
        "generated_cabin": {
            "igs": str(output),
            "ocx": str(output.with_suffix(".3docx")),
            "replaces": "0.14_舱室初始模型",
        },
        "water_tank_source": str(water_source),
        "water_tank_reference_iges": str(water_reference),
        "scheme_parameters": json_data,
        "manual_targets": dict(targets or {}),
        "v5_parameters": parameters,
        "mapping_log": mapping_log,
    }
    try:
        (output_dir / "cabin.mapping.json").write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    except OSError as exc:
        emit(f"舱室映射记录写入失败（不影响舱室生成）：{exc}")
    return output, water_reference


def generate(json_path, cabin_targets=None, emit: Emit = print) -> None:
    """按方案 JSON 文件生成货舱结构，最终输出 finalship.igs。"""
    cabin_targets = dict(cabin_targets or {})
    print('generate_igs_worker')
    time1 = time.time()
    with open(json_path, 'r', encoding='utf-8') as f:
        json_data = json.load(f)


    print('y布筋位置')
    y_panel_list, y_stiff_list = y_candidates(json_path)
    print(y_panel_list)
    print(y_stiff_list)





    print('z布筋位置')
    z_panel_list, z_stiff_list = z_candidates(json_path)
    print(z_stiff_list)
    print(z_panel_list)

    # 0.14 是必需输入：先按当前方案生成舱室模型，
    # 后续 Y/内舱壁结果生成后合并进结构输出。
    cabin_igs, water_tank_igs = generate_cabin(json_data, json_path, cabin_targets, emit)
    emit(f"已生成舱室几何联动模型：{cabin_igs}")
    water_tank_path = str(water_tank_igs)
    emit(f"已单独导出 0.15 水舱：{water_tank_path}")




    # 底部强框位置（含舱壁）、顶部强框位置（不含舱壁）
    print('顶部底部强框')
    bottom_xlist, top_xlist = x_candidates(json_path)
    print(bottom_xlist)
    print(top_xlist)


    # time.sleep(1000)





    # get_generateY_params(json_path, x_candidates_list)
    with open(json_path, 'r', encoding='utf-8') as f:
            json_data = json.load(f)
    df_1 = pd.read_excel(json_data["0.10_舱壁位置"], sheet_name = "主尺度信息", header=None)
    df_2 = pd.read_excel(json_data["0.10_舱壁位置"], sheet_name = "甲板舱口围输入", header=None)
    df_3 = pd.read_excel(json_data["0.10_舱壁位置"], sheet_name = "阈值", header=None)
    # filter_yz_x_file(
    #     json_data["0.12_舱段起始位置"],
    #     json_data["0.13_舱段结束位置"],
    # )
    # print(df_3)


    #TODO Y平面
    emit("正在生成Y平面和内舱壁，预计15s")
    generate_y(**get_generateY_params(json_path,
                                      bottom_xlist,
                                      top_xlist,
                                      y_stiff_list,
                                      water_tank_iges_path=water_tank_path,
                                      ))
    emit("已生成Y平面")

    generate_innerY(**get_generate_innerY_params(json_path, 
                                                 bottom_xlist, 
                                                 top_xlist, 
                                                 get_max_y(os.path.join('data','stepinfo/steps_result.json'))))
    emit("已生成内舱壁")

    if cabin_igs:
        merge_iges_files(
            [
                os.path.join('data', 'y_faces_refined.igs'),
                os.path.join('data', 'newneicangbi.igs'),
                str(cabin_igs),
            ],
            os.path.join('data', 'structure_with_cabin.igs'),
        )
        emit("已合并舱室几何：data/structure_with_cabin.igs")

    # # Z平面
    # print('-' * 50)
    # print(y_stiff_list)
    # print(bottom_xlist)
    # print(top_xlist)
    print('-' * 50)
    filter_yz_x_file(
        os.path.join('data', 'stepinfo', 'dk2_sections.json'),
        json_data["0.12_舱段起始位置"],
        json_data["0.13_舱段结束位置"],
        os.path.join('data', 'stepinfo', 'dk2_sections.json')
    )
    print(df_3)


    run_pipelineZ(
        'data', y_stiff_list,
        get_max_y(os.path.join('data', 'stepinfo', 'steps_result.json')),
        bottom_xlist, top_xlist,
        json_data['3.1_2平台高度'], json_data['3.2_3平台高度'],
        bottom_xlist, y_panel_list,
        json_data['0.12_舱段起始位置'], json_data['0.13_舱段结束位置'],
        json_data['0.11_船壳文件位置'],
        water_tank_iges_path=water_tank_path,
    )

    import re 
    nums = re.findall(r'\d+', json_data["0.4_梁拱"])
    nums_1 = re.findall(r'\d+', json_data["4.2_主甲板纵骨间距"])
    print(nums,nums_1,df_2.iloc[1,1])
    maindeck_info = run_pipelineZmaindeck(
        'data',
        json_data["0.3_主甲板高度"],
        int(nums[0]),
        int(nums[1]),
        json_data["0.7_双壳宽度"],
        get_max_y(os.path.join('data','stepinfo/steps_result.json')),
        [int(nums_1[0]),int(nums_1[1])],
        json_data["0.12_舱段起始位置"],
        json_data["0.13_舱段结束位置"],
        df_2.iloc[1,1],
        df_2.iloc[7,1]
    )

    run_pipelineZhatch(
        'data',
        json_data["0.3_主甲板高度"],
        int(nums[0]),
        int(nums[1]),
        json_data["0.7_双壳宽度"],
        get_max_y(os.path.join('data','stepinfo/steps_result.json')),
        json_data["0.2_舱口围甲板高度"],
        json_data["0.12_舱段起始位置"],
        json_data["0.13_舱段结束位置"],
        df_2.iloc[1,1],
        df_2.iloc[10,1],
        df_2.iloc[11,1],
        df_2.iloc[12,1]
    )
    print(z_panel_list[0])
    split(
        os.path.join('data',"6_finez.igs"),
        os.path.join('data',"z_bottom_face.igs"),
        os.path.join('data',"6_finez_test.igs"))

    run_pipelineZinner(
        'data',
        bottom_xlist,
        y_panel_list,
        z_panel_list[1],
        y_stiff_list,
        df_3,
        json_data["0.12_舱段起始位置"],
        json_data["0.13_舱段结束位置"],
        json_data['0.11_船壳文件位置']
    )


    # ========== 添加X方向范围限制 ==========
    Xstart = json_data["0.12_舱段起始位置"]
    Xend = json_data["0.13_舱段结束位置"]
    # Xstart = 169200  # 替换为你的起始X坐标
    # Xend = 219400    # 替换为你的结束X坐标

    # 过滤bottom_xlist，保留在范围内的值
    bottom_xlist = [x for x in bottom_xlist if Xstart <= x <= Xend]

    # 过滤top_xlist，保留在范围内的值
    top_xlist = [x for x in top_xlist if Xstart <= x <= Xend]

    print(f"限制X范围 [{Xstart}, {Xend}] 后:")
    print("bottom_xlist:", bottom_xlist)
    print("top_xlist:", top_xlist)
    # =========================================


    #X平面
    run_pipelineX(
        'data',
        get_max_y(os.path.join('data','stepinfo/steps_result.json')),
        json_data['3.1_2平台高度'],
        json_data['0.2_舱口围甲板高度'],
        z_panel_list, 
        z_stiff_list,
        y_panel_list, 
        y_stiff_list,

        bottom_xlist, top_xlist,
        json_data['0.11_船壳文件位置'],
        water_tank_path,
        df_2.iloc[1,1]
    )

    # Z方向顶部水密盖板：复用 X 方向水密横舱壁成果。
    # X 取 WaterTight 横舱壁最小/最大 X；
    # Z 取主甲板裁剪后边界点的最大 Z（maindeck_pipeline 返回值）；
    # Y 只保留半个船宽，由主甲板边界点的 Y 自动判断保留正/负半轴。
    # OCX 以 data/tmp.3docx 空模板新建，只含这一块 Z 方向板，
    # 不写入/不追加到 X 方向 OCX。

    cover_z_mm = None
    maindeck_y_values = None
    if isinstance(maindeck_info, dict):
        cover_z_mm = maindeck_info.get('mdeck_z_top_mm')
        maindeck_y_values = maindeck_info.get('mdeck_boundary_y_mm')
    if cover_z_mm is not None:
        cover_z_mm = float(cover_z_mm)
        emit("顶部水密盖板高度取主甲板边界最大 Z：%g mm" % cover_z_mm)
    else:
        print("警告：主甲板流程未返回 mdeck_z_top_mm，顶部盖板高度回退为横舱壁最高点")
    top_cover = run_pipelineZtopcover(
        'data',
        hengcangbi_iges_path=os.path.join('data', 'hengcangbi.igs'),
        ocx_in_path=os.path.join('data', 'ocx_with_X.3docx'),
        ocx_base_path=os.path.join('data', 'tmp.3docx'),
        output_iges_path=os.path.join('data', 'z_top_cover.igs'),
        output_ocx_path=os.path.join('data', 'z_top_cover.3docx'),
        z_mm=cover_z_mm,
        maindeck_y_values_mm=maindeck_y_values,
    )
    emit(
        "已生成Z方向顶部水密盖板：%s（OCX：%s，Panel：%s）"
        % (top_cover['iges_path'], top_cover['ocx_path'], top_cover['panel_name'])
    )



    data_root = 'data'
    file_list = [
        os.path.join(data_root, 'y_faces_refined.igs'),
        os.path.join(data_root, 'refined_hengcangbi_1.igs'),
        os.path.join(data_root, 'hfinal_faces_refined.igs'),
        os.path.join(data_root, '7_refined_maindeck.igs'),
        os.path.join(data_root, 'hatch_coaming_y.igs'),
        os.path.join(data_root, 'quad_sections.igs'),
        os.path.join(data_root, 'newneicangbi.igs'),
        os.path.join(data_root, 'quad_sections.igs'),
        os.path.join(data_root, 'output_with_edges.igs'),
        os.path.join(data_root, '5_x_fr_bottom.igs'),
        os.path.join(data_root, '6_x_fr_top.igs'),
        os.path.join(data_root, '6_finez.igs')
    ]
    merge_iges_files(
        file_list,
        'finalship.igs'
    )

    time2 = time.time()
    from datetime import timedelta

    diff = timedelta(seconds=time2 - time1)
    print(f"耗时: {diff}")  # 例如: 0:01:30.123456
