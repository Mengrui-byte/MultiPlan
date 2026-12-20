import math
import os
import sys
import tempfile
from pathlib import Path


parent_dir = Path(__file__).resolve().parent
sys.path.insert(0, str(parent_dir))

import make_x_face_pipeline as legacy
from otherFunc.merge import merge_iges_files


def _normalize_x_values(values, name):
    if values is None:
        raise ValueError(f"{name} 不能为空")

    normalized = []
    for index, raw_value in enumerate(values):
        try:
            value = float(raw_value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{name}[{index}] 不是有效数字: {raw_value}") from exc
        if not math.isfinite(value):
            raise ValueError(f"{name}[{index}] 不是有限数值: {raw_value}")
        normalized.append(value)

    if not normalized:
        raise ValueError(f"{name} 不能为空")
    return sorted(normalized)


def _single_task_paths(work_root, kind, index, x_value):
    task_root = os.path.join(work_root, f"{kind}_{index:04d}_{x_value:.3f}")
    os.makedirs(task_root, exist_ok=True)
    return {
        "step": os.path.join(task_root, "step.igs"),
        "bottom_edges": os.path.join(task_root, "bottom_edges.igs"),
        "top_edges": os.path.join(task_root, "top_edges.igs"),
        "face": os.path.join(task_root, "face.igs"),
    }


def _require_output(path, label):
    if not os.path.isfile(path) or os.path.getsize(path) == 0:
        raise RuntimeError(f"{label} 未生成有效文件: {path}")


def _run_single_x(kind, index, x_value, y_max, shape_path, json_path, work_root):
    paths = _single_task_paths(work_root, kind, index, x_value)

    # 每次只向原函数传一个 X，建模算法与原单值流程完全一致。
    legacy.main(y_max, [x_value], json_path, paths["step"])
    _require_output(paths["step"], f"X={x_value} 台阶轮廓")

    bottom_values = [x_value] if kind == "bottom" else []
    top_values = [x_value] if kind == "top" else []
    legacy.get_edge(
        shape_path,
        bottom_values,
        top_values,
        [paths["bottom_edges"], paths["top_edges"]],
    )

    edge_path = paths[f"{kind}_edges"]
    _require_output(edge_path, f"X={x_value} 船壳截面")

    try:
        legacy.extract_face([edge_path], [paths["step"]], [paths["face"]])
    except SystemExit as exc:
        raise RuntimeError(f"X={x_value} 原单值建面流程退出: {exc}") from exc

    _require_output(paths["face"], f"X={x_value} 未切割面")
    return paths


def _run_x_batch(kind, x_values, y_max, shape_path, json_path, work_root):
    outputs = []
    failures = []

    for index, x_value in enumerate(x_values):
        print(f"[X批量] {kind} {index + 1}/{len(x_values)}: X={x_value}")
        try:
            outputs.append(
                _run_single_x(
                    kind,
                    index,
                    x_value,
                    y_max,
                    shape_path,
                    json_path,
                    work_root,
                )
            )
        except (Exception, SystemExit) as exc:
            failures.append((x_value, str(exc)))
            print(f"[X批量] X={x_value} 失败: {exc}")

    if failures:
        detail = "; ".join(f"X={x}: {message}" for x, message in failures)
        raise RuntimeError(f"{kind} 批量建面失败 {len(failures)}/{len(x_values)}: {detail}")

    return outputs


def _merge_task_outputs(outputs, key, output_path):
    input_paths = [item[key] for item in outputs]
    merge_iges_files(input_paths, output_path)


def run_pipeline(
        data_root,
        y_max,
        platform_4,
        cangkouwei_z,
        z_panel_list,
        z_stiff_list,
        y_panel_list,
        y_stiff_list,
        bottom_xlist,
        top_xlist,
        shape_iges_path=None,
        water_tank_iges_path=None,
        B=None
):
    bottom_list = _normalize_x_values(bottom_xlist, "bottom_xlist")
    top_list = _normalize_x_values(top_xlist, "top_xlist")

    shape_path = shape_iges_path or os.path.join(data_root, "shape_3.igs")
    if shape_iges_path and not os.path.isabs(shape_path) and not os.path.dirname(shape_path):
        shape_path = os.path.join(data_root, shape_path)
    json_path = os.path.join(data_root, "stepinfo/dk2_sections.json")

    # 与原流水线一致，截面辅助文件只生成一次。
    section_positions = []
    for index in range(len(bottom_list) - 1):
        first = bottom_list[index]
        second = bottom_list[index + 1]
        if second - first > 3000:
            if ((first + second) / 2) < 310000:
                section_positions.append((first + second) / 2)
    legacy.generate_sections(
        section_positions,
        y_panel_list[1],
        z_panel_list[1],
        shape_path,
        os.path.join(data_root, "quad_sections.igs"),
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "ocx_with_X_add.3docx")
    )

    print("STEP1-4: 按单个 X 顺序生成并汇总强框面")
    with tempfile.TemporaryDirectory(prefix="x_batch_", dir=data_root) as work_root:
        bottom_outputs = _run_x_batch(
            "bottom", bottom_list, y_max, shape_path, json_path, work_root
        )
        top_outputs = _run_x_batch(
            "top", top_list, y_max, shape_path, json_path, work_root
        )

        _merge_task_outputs(
            bottom_outputs, "step", os.path.join(data_root, "2_step_bottom.igs")
        )
        _merge_task_outputs(
            top_outputs, "step", os.path.join(data_root, "2_step_top.igs")
        )
        _merge_task_outputs(
            bottom_outputs,
            "bottom_edges",
            os.path.join(data_root, "3_edges_bottom.igs"),
        )
        _merge_task_outputs(
            top_outputs,
            "top_edges",
            os.path.join(data_root, "3_edges_top.igs"),
        )
        _merge_task_outputs(
            bottom_outputs, "face", os.path.join(data_root, "4_x_step_bottom.igs")
        )
        _merge_task_outputs(
            top_outputs, "face", os.path.join(data_root, "4_x_step_top.igs")
        )

    print("STEP5: 使用原流程切割顶部和底部强框结构")
    legacy.clip_bottom(
        [
            os.path.join(data_root, "4_x_step_top.igs"),
            os.path.join(data_root, "4_x_step_bottom.igs"),
        ],
        [
            os.path.join(data_root, "5_x_fr_top.igs"),
            os.path.join(data_root, "5_x_fr_bottom.igs"),
        ],
        platform_4,
        [True, False],
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "ocx_with_X_bottom.3docx"),
        shape_path,
        water_tank_iges_path,
        B/2
    )

    legacy.cut_face_top(
        os.path.join(data_root, "5_x_fr_top.igs"),
        os.path.join(data_root, "7_refined_maindeck.igs"),
        os.path.join(data_root, "6_x_fr_top.igs"),
        platform_4,
        cangkouwei_z,
        False,
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "ocx_with_X_top.3docx"),
        shape_path,
        water_tank_iges_path,
        B/2
    )

    print("STEP6: 使用原流程生成水密横舱壁")
    legacy.process_iges(
        os.path.join(data_root, "2_step_bottom.igs"),
        os.path.join(data_root, "7_mirror_bottom.igs"),
        cangkouwei_z,
    )
    legacy.make_hengcangbi(
        os.path.join(data_root, "7_mirror_bottom.igs"),
        json_path,
        os.path.join(data_root, "hengcangbi.igs"),
        os.path.join(data_root, "hengcangbi_1.igs"),
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "ocx_with_X.3docx"),
        cangkouwei_z,
        platform_4,
        z_panel_list,
        y_panel_list,
        water_tank_iges_path,
    )

    print("STEP7: 使用原流程生成横舱壁布筋")
    legacy.refine_x(
        os.path.join(data_root, "hengcangbi_1.igs"),
        os.path.join(data_root, "refined_hengcangbi.igs"),
        os.path.join(data_root, "refined_hengcangbi.igs"),
        os.path.join(data_root, "ocx_with_X.3docx"),
        os.path.join(data_root, "ocx_with_X_with_stiffenerd.3docx"),
        z_panel_list,
        z_stiff_list,
        y_panel_list,
        y_stiff_list,
        platform_4,
    )
    legacy.refine_xv2(
        os.path.join(data_root, "hengcangbi.igs"),
        os.path.join(data_root, "refined_hengcangbi_1.igs"),
        os.path.join(data_root, "refined_hengcangbi_1.igs"),
        os.path.join(data_root, "ocx_with_X_with_stiffenerd.3docx"),
        os.path.join(data_root, "ocx_with_X_with_stiffenerd.3docx"),
        z_panel_list,
        z_stiff_list,
        y_panel_list,
        y_stiff_list,
        platform_4,
    )

    # print("X 批量建模完成")
