import os
from typing import Callable

from PyQt5.QtCore import QObject, pyqtSignal

import pandas as pd
import json
from convert_utils import get_generate_innerY_params, get_generateStepinfo_params, get_generateY_params
# from generate_Y.generate_innerY import generate_innerY
from otherFunc.get_max_y import get_max_y
from otherFunc.merge import merge_iges_files

from analyze_xlsx.read_xlsx import read_xlsx, get_xlist_for_stage0
from generate_stepinfov2.generate_stepinfo import generate_stepinfo
# from generate_Y.generate_Y_331 import generate_y


from generate_Y_62.generate_Y_915 import generate_y
from generate_Y_62.generate_innerYv7 import generate_innerY


from refine_x62.make_x_face_pipeline_batch import run_pipeline as run_pipelineX
from refine_z_63.top_cover.make_top_cover_pipeline import run_pipeline as run_pipelineZtopcover
from refine_z_63.make_z_face_pipeline727 import run_pipeline as run_pipelineZ
from refine_z_63.split_bottom_face import split
from refine_z_63.maindeck.maindeck_pipeline import run_pipeline as run_pipelineZmaindeck
from refine_z_63.hatch_coaming.hatch_coaming_pipeline import run_pipeline as run_pipelineZhatch
from refine_z_63.inner_bottom.make_inner_bottom_pipeline import run_pipeline as run_pipelineZinner
from parameter_gui_app.filter_dk2_sections import filter_yz_x_file
import time
import sys
import traceback
from pathlib import Path
import uuid
from cargo_hold_service import inspect_model, generate_model, build_gui_cabin_targets, generate_water_tank
from parameter_gui_app.hull_params import resolve_hull_half_breadth
import threading
import engine_room_service


# def 



class PreprocessWorker(QObject):
    status = pyqtSignal(str)
    failed = pyqtSignal(str)
    finished = pyqtSignal()

    def __init__(self, data: str) -> None:
        super().__init__()
        self.data = data
        
    def run(self) -> None:
        try:
            self.status.emit("正在根据输入计算舱壁位置和台阶面，预计50s")
            read_xlsx(self.data['0.10_舱壁位置'])
            get_xlist_for_stage0()

            params = {
                #0.1装箱布置
                'unit_z': 2895 if self.data['0.1_集装箱布置'] == '高箱' else 2592,
                #0.9纵桁间距
                'unit_y': self.data['0.9_纵桁间距'],
                # #0.8第一个纵桁
                'y_start': self.data['0.8_第一个纵桁'],
                # #0.6  4平台高度
                'z_second': self.data['0.6_4平台高度'],
                # 'y_start': 0,
                #0.5双层底高度
                'z_start': self.data['0.5_双层底高度'],
                #0.2_舱口围甲板高度
                'z_max': self.data['0.2_舱口围甲板高度'],
                #0.7双壳宽度
                'deltay': self.data['0.7_双壳宽度'],
                # 阈值所在文件位置
                'place': self.data['0.10_舱壁位置'],
                # 船壳igs所在位置
                "shape": self.data['0.11_船壳文件位置']
            }
            generate_stepinfo(**params)

            self.status.emit("已完成台阶面信息计算")

        except Exception as exc:
            print(file=sys.stderr,
                  flush=True)
            traceback.print_exc(file=sys.stderr)
            sys.stderr.flush()

            self.failed.emit(
                f"预处理失败：{exc}"
            )
        finally:
            self.finished.emit()





class GenerateIgsWorker(QObject):
    status = pyqtSignal(str)
    failed = pyqtSignal(str)
    finished = pyqtSignal()

    def __init__(self, json_path: str, cabin_targets=None) -> None:
        super().__init__()
        self.json_path = json_path
        self.cabin_targets = dict(cabin_targets or {})

    def run(self) -> None:
        # 机舱与货舱几何互不依赖：机舱在子进程里与下面的货舱步骤并行，结束前汇合。
        engine_room_job = self._start_engine_room()
        try:
            print('generate_igs_worker')
            time1 = time.time()


            def get_y_candidates(json_path):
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
            
            def get_z_candidates(json_path):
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

            def get_x_candidates(json_path):
                with open(json_path, 'r', encoding='utf-8') as f:
                    json_data = json.load(f)

                data_root = 'data'
                with open(os.path.join(data_root, 'x_list.json'), 'r', encoding='utf-8') as f:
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
                print("!!!!!!!!!!!!!!!")
                print(x_lists)
                print(segs_1_1)
                print(segs_4_1)
                # import time 
                # time.sleep(1000)

                return bottom_xlist, top_xlist


            with open(self.json_path, 'r', encoding='utf-8') as f:
                json_data = json.load(f)

            
            print('y布筋位置')
            y_panel_list, y_stiff_list = get_y_candidates(self.json_path)
            print(y_panel_list)
            print(y_stiff_list)
            




            print('z布筋位置')
            z_panel_list, z_stiff_list = get_z_candidates(self.json_path)
            print(z_stiff_list)
            print(z_panel_list)

            # 0.14 是必需输入：先按当前方案生成舱室模型，
            # 后续 Y/内舱壁结果生成后合并进结构输出。
            cabin_igs, water_tank_igs = self._generate_cabin(json_data, self.cabin_targets)
            self.status.emit(f"已生成舱室几何联动模型：{cabin_igs}")
            water_tank_path = str(water_tank_igs)
            self.status.emit(f"已单独导出 0.15 水舱：{water_tank_path}")
            

            

            # 底部强框位置（含舱壁）、顶部强框位置（不含舱壁）
            print('顶部底部强框')
            bottom_xlist, top_xlist = get_x_candidates(self.json_path)
            print(bottom_xlist)
            print(top_xlist)


            # time.sleep(1000)



            

            # get_generateY_params(self.json_path, x_candidates_list)
            with open(self.json_path, 'r', encoding='utf-8') as f:
                    json_data = json.load(f)
            df_1 = pd.read_excel(json_data["0.10_舱壁位置"], sheet_name = "主尺度信息", header=None)
            df_2 = pd.read_excel(json_data["0.10_舱壁位置"], sheet_name = "甲板舱口围输入", header=None)
            df_3 = pd.read_excel(json_data["0.10_舱壁位置"], sheet_name = "阈值", header=None)
            # filter_yz_x_file(
            #     r"C:\Users\wangxiaoxuan\Desktop\多方案0804\data\stepinfo\dk2_sections.json",
            #     json_data["0.12_舱段起始位置"],
            #     json_data["0.13_舱段结束位置"],
            #     r"C:\Users\wangxiaoxuan\Desktop\多方案0804\data\stepinfo\dk2_sections.json"
            # )
            # print(df_3)

            
            #TODO Y平面
            self.status.emit("正在生成Y平面和内舱壁，预计15s")
            generate_y(**get_generateY_params(self.json_path,
                                              bottom_xlist,
                                              top_xlist,
                                              y_stiff_list,
                                              water_tank_iges_path=water_tank_path,
                                              ))
            self.status.emit("已生成Y平面")

            generate_innerY(**get_generate_innerY_params(self.json_path, 
                                                         bottom_xlist, 
                                                         top_xlist, 
                                                         get_max_y(os.path.join('data','stepinfo/steps_result.json'))))
            self.status.emit("已生成内舱壁")

            if cabin_igs:
                merge_iges_files(
                    [
                        os.path.join('data', 'y_faces_refined.igs'),
                        os.path.join('data', 'newneicangbi.igs'),
                        str(cabin_igs),
                    ],
                    os.path.join('data', 'structure_with_cabin.igs'),
                )
                self.status.emit("已合并舱室几何：data/structure_with_cabin.igs")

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
                self.status.emit("顶部水密盖板高度取主甲板边界最大 Z：%g mm" % cover_z_mm)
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
            self.status.emit(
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



        except Exception as exc:
            print(file=sys.stderr,
                  flush=True)
            traceback.print_exc(file=sys.stderr)
            sys.stderr.flush()

            self.failed.emit(
                f"生成失败：{exc}"
            )
        finally:
            self._finish_engine_room(engine_room_job)
            self.finished.emit()

    def _start_engine_room(self):
        """按方案 7.1 决定是否生成机舱；返回 (线程, 结果) 或 None。"""
        try:
            with open(self.json_path, 'r', encoding='utf-8') as f:
                scheme = json.load(f)
            if not engine_room_service.is_enabled(scheme):
                self.status.emit("7.1 机舱生成=否，跳过机舱")
                return None
            out_dir = engine_room_service.default_output_dir()
        except Exception as exc:
            self.failed.emit(f"机舱生成失败：{exc}")
            return None

        result = {}

        def work():
            try:
                result['value'] = engine_room_service.run_engine_room(
                    scheme, Path(self.json_path), out_dir, emit=self.status.emit)
            except Exception as exc:  # 机舱失败不影响货舱
                traceback.print_exc(file=sys.stderr)
                result['error'] = exc

        thread = threading.Thread(target=work, name='engine_room', daemon=True)
        thread.start()
        return thread, result

    def _finish_engine_room(self, job) -> None:
        if job is None:
            return
        thread, result = job
        if thread.is_alive():
            self.status.emit("货舱步骤已结束，等待机舱生成完成")
        thread.join()
        if 'error' in result:
            self.failed.emit(f"机舱生成失败：{result['error']}")

    def _generate_cabin(self, json_data, targets):
        water_value = str(json_data.get("0.15_水舱文件位置") or "").strip()
        if not water_value:
            raise ValueError("请设置 0.15 水舱文件位置")
        water_source = (Path(self.json_path).resolve().parent / Path(water_value.replace("\\", "/")).expanduser()).resolve()
        if not water_source.is_file():
            # 方案里可能是别人机器上的绝对路径，回退到项目 data/ 下的同名文件
            fallback = Path(__file__).resolve().parents[1] / "data" / Path(water_value.replace("\\", "/")).name
            if fallback.is_file():
                self.status.emit(f"0.15 水舱文件 {water_value} 不存在，改用 {fallback}")
                water_source = fallback.resolve()
        if water_source.suffix.lower() not in {".igs", ".iges"}:
            raise ValueError("0.15 水舱文件必须为 .igs 或 .iges")
        if not water_source.is_file():
            raise FileNotFoundError(f"0.15 水舱文件不存在：{water_source}")

        source_value = str(json_data.get("0.14_舱室初始模型", "")).strip()
        if not source_value:
            raise ValueError("未提供 0.14_舱室初始模型，无法进行舱室几何联动")
        source = Path(source_value).expanduser()
        if not source.is_absolute():
            source = (Path(self.json_path).resolve().parent / source).resolve()
            if not source.exists():
                source = (Path(__file__).resolve().parents[1] / source_value).resolve()
        if not source.exists():
            raise FileNotFoundError(f"0.14 舱室初始模型不存在：{source}")

        model = inspect_model(source)
        # 双壳宽度对应“半船宽 − 双壳宽度”，半船宽优先从配置表型宽读取，
        # 读取不到时回退到 steps_result.json 的 max_y。
        hull_half_breadth = resolve_hull_half_breadth(json_data, self.json_path)
        if hull_half_breadth is not None:
            self.status.emit(f"舱室双壳宽度计算使用半船宽 {hull_half_breadth:g} mm")
        # 关键：以默认方案的原始坐标识别 0.14 中的对应平面，再把当前方案
        # 的目标坐标交给 v5 生成新舱室；不再依赖“可编辑平面按顺序排列”。
        automatic, mapping_log = build_gui_cabin_targets(
            model, json_data, hull_half_breadth=hull_half_breadth)
        changed = 0
        for message in mapping_log:
            print(f"舱室参数映射：{message}", flush=True)
            if '→' in message:
                changed += 1
                self.status.emit(f"舱室参数：{message}")
        if targets:
            automatic.update(targets)
        self.status.emit(
            f"舱室平面已按当前方案自动匹配：{changed} 个坐标更新"
            + (f"，另有 {len(targets)} 个手工 v5 目标覆盖" if targets else "")
        )

        output_dir = (Path(__file__).resolve().parents[1] / "data" / "cabin_runs" /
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
            self.status.emit(f"舱室映射记录写入失败（不影响舱室生成）：{exc}")
        return output, water_reference




# y布筋位置
# [910.0, 1820.0, 3570.0, 4410.0, 6090.0, 6930.0, 8610.0, 9450.0, 11130.0, 11970.0, 13650.0, 14490.0, 16170.0, 17010.0, 18690.0, 19530.0, 21210.0, 22050.0, 22890.0, 23900.0, 24700.0, 25500.0]
# [2730.0, 7770.0, 12810.0, 17850.0, 23100.0]
# z布筋位置
# [793, 1586, 3173.0, 3966.0, 4759.0, 6160.0, 7125.0, 9055.0, 10020.0, 11950.0, 12915.0, 14845.0, 15810.0, 18222.0, 19669.0, 21117.0, 22564.0, 24012.0, 25459.0, 26907.0, 28354.0]
# [22565.0, 16775.0, 10985.0, 5195.0]
# [77700.0, 81900.0, 86100.0, 90300.0, 92250.0, 96450.0, 100650.0, 104850.0, 106800.0, 111000.0, 115200.0, 119400.0, 121350.0, 125550.0, 129750.0, 133950.0, 135900.0, 140100.0, 144300.0, 148500.0, 150450.0, 154650.0, 158850.0, 163050.0, 165000.0, 169200.0, 173400.0, 177600.0, 179550.0, 183750.0, 187950.0, 192150.0, 194100.0, 198300.0, 202500.0, 206700.0, 208650.0, 212850.0, 217050.0, 221250.0, 223600.0, 227800.0, 232000.0, 236200.0, 238300.0, 241366.0, 244432.0, 247500.0, 249450.0, 253650.0, 257850.0, 262050.0, 264000.0, 268200.0, 272400.0, 276600.0, 278550.0, 282750.0, 286950.0, 291150.0, 293100.0, 297300.0, 301500.0, 305700.0, 307650.0, 311850.0, 316050.0, 320250.0, 322200.0, 326400.0, 330600.0, 334800.0]
