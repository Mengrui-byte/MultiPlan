# -*- coding: utf-8 -*-
import copy
import hashlib
import json
import os
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Tuple

from PyQt5.QtCore import Qt, QThread
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QApplication,
    QFileDialog,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSizePolicy,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from .cascade_dialog import edit_cascade_segments_dialog
from .cabin_plane_dialog import CabinPlaneDialog
from .hull_params import resolve_hull_half_breadth
from .generation import GenerateIgsWorker, PreprocessWorker
from .models import ParamDef, RowBinding
from .occ_viewer import (
    BRep_Tool,
    IFSelect_RetDone,
    IGESControl_Reader,
    OCC_IMPORT_ERROR,
    STEPControl_Reader,
    TopAbs_VERTEX,
    qtViewer3d,
    topods,
)
from .param_defs728 import PARAM_DEFS
from .value_utils import INTEGER_RE, parse_scalar, parse_value_list, value_to_text


class ParameterGUI(QMainWindow):
    COLUMNS = ["序号", "参数名称", "符号", "参数值", "均分数量", "数值列表", "变化要求", "备注"]
    GLOBAL_GROUP = "货舱区全局"
    DYNAMIC_LIST_PARAM_KEYS = ("1.1_强框间距", "4.1_肋板间距")
    # DYNAMIC_LIST_PARAM_KEYS = ("1.1_强框间距", "2.2_管弄肋板间距", "4.1_肋板间距")
    DEFAULT_CASCADE_COUNT = 3

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("参数 JSON 编辑器 + OCC 模型查看器")
        self.resize(1500, 900)
        self.bindings: Dict[str, RowBinding] = {}
        self.group_tab_indexes: Dict[str, int] = {}
        self.cascade_segments: Dict[str, List[Dict[str, Any]]] = {}
        self.cascade_buttons: Dict[str, QPushButton] = {}
        self.global_params_confirmed = False
        self.current_x_list_count: Optional[int] = None
        self.suppress_table_updates = False
        self.current_shape = None
        self.current_model_path = ""
        self.json_path = ""
        self.generate_thread: Optional[QThread] = None
        self.generate_worker: Optional[GenerateIgsWorker] = None
        self.confirm_global_btn: Optional[QPushButton] = None
        self.rollback_global_btn: Optional[QPushButton] = None
        self.generate_igs_btn: Optional[QPushButton] = None
        self.picked_points: List[Any] = []
        self.cabin_targets: Dict[str, str] = {}
        self.cabin_source_path = ""
        self.cabin_source_sha256 = ""
        # 保留方案 JSON 中非表格字段（例如 0.14_舱室基准参数），
        # 避免保存/生成时把舱室自动匹配所需的基准信息丢掉。
        self.extra_json_data: Dict[str, Any] = {}
    

        self._build_ui()
        self.restore_defaults(show_message=False)

    def _build_ui(self) -> None:
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self._build_parameter_panel())
        splitter.addWidget(self._build_occ_panel())
        splitter.setSizes([980, 520])
        # fix
        splitter.setStretchFactor(0,0)
        splitter.setStretchFactor(1,1)
        #fix
        self.setCentralWidget(splitter)

    def _build_parameter_panel(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)

        button_row = QHBoxLayout()
        open_json_btn = QPushButton("打开 JSON")
        open_json_btn.clicked.connect(self.open_json)
        button_row.addWidget(open_json_btn)

        save_json_btn = QPushButton("保存 JSON")
        save_json_btn.clicked.connect(self.save_json)
        button_row.addWidget(save_json_btn)

        restore_btn = QPushButton("恢复默认值")
        restore_btn.clicked.connect(self.restore_defaults)
        button_row.addWidget(restore_btn)

        self.confirm_global_btn = QPushButton("确定 0 组参数")
        self.confirm_global_btn.clicked.connect(self.confirm_global_params)
        button_row.addWidget(self.confirm_global_btn)

        self.rollback_global_btn = QPushButton("回退修改 0 组参数")
        self.rollback_global_btn.clicked.connect(self.rollback_global_params)
        button_row.addWidget(self.rollback_global_btn)

        self.generate_igs_btn = QPushButton("生成 IGS")
        self.generate_igs_btn.clicked.connect(self.generate_igs)
        button_row.addWidget(self.generate_igs_btn)

        cabin_btn = QPushButton("舱室平面参数（v5）")
        cabin_btn.clicked.connect(self.edit_cabin_planes)
        button_row.addWidget(cabin_btn)

        water_tank_btn = QPushButton("选择水舱 IGES")
        water_tank_btn.clicked.connect(self.choose_water_tank_source)
        button_row.addWidget(water_tank_btn)

        button_row.addStretch()
        layout.addLayout(button_row)

        self.tabs = QTabWidget()
        for group in self._group_names():
            table = self._build_group_table(group)
            self.group_tab_indexes[group] = self.tabs.addTab(table, group)
        layout.addWidget(self.tabs)
        self._apply_stage_visibility()

        self.status_output = QTextEdit()
        self.status_output.setReadOnly(True)
        self.status_output.setFixedHeight(110)
        self.status_output.setStyleSheet("background-color: #f8f8f8;")
        layout.addWidget(self.status_output)

        return panel

    def _build_group_table(self, group: str) -> QTableWidget:
        params = [param for param in PARAM_DEFS if param.group == group]
        table = QTableWidget(len(params), len(self.COLUMNS))
        table.setHorizontalHeaderLabels(self.COLUMNS)
        table.setAlternatingRowColors(True)
        table.setWordWrap(True)
        table.verticalHeader().setVisible(False)
        table.setSelectionBehavior(QTableWidget.SelectRows)
        table.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        header = table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(2, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(5, QHeaderView.Stretch)
        header.setSectionResizeMode(6, QHeaderView.Stretch)
        header.setSectionResizeMode(7, QHeaderView.ResizeToContents)

        for row, param in enumerate(params):
            values = [
                param.serial,
                param.name,
                param.symbol,
                param.default,
                param.split_count,
                self._format_split_values(param.split_values),
                param.requirement,
                param.remark,
            ]
            for column, value in enumerate(values):
                editable = column in {3, 4, 5}
                item = self._make_item(value, editable=editable)
                if column in {4, 5} and not param.split:
                    item.setText("")
                    item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                    item.setBackground(QColor("#eeeeee"))
                if column in {0, 1, 2, 6, 7}:
                    item.setBackground(QColor("#f6f6f6"))
                table.setItem(row, column, item)

            table.setRowHeight(row, 36)
            self.bindings[param.key] = RowBinding(param=param, table=table, row=row)
            if param.key in self.DYNAMIC_LIST_PARAM_KEYS:
                button = QPushButton("编辑分段")
                button.clicked.connect(lambda _checked=False, key=param.key: self.edit_cascade_segments(key))
                self.cascade_buttons[param.key] = button
                table.setCellWidget(row, 5, button)

        table.itemChanged.connect(self.on_table_item_changed)
        return table

    def _build_occ_panel(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        # fix
        layout.setContentsMargins(0,0,0,0)
        layout.setSpacing(0)
        #fix

        button_row = QHBoxLayout()
        open_model_btn = QPushButton("打开模型")
        open_model_btn.clicked.connect(self.open_model)
        button_row.addWidget(open_model_btn)

        self.reset_model_btn = QPushButton("重置视图")
        self.reset_model_btn.clicked.connect(self.reset_view)
        button_row.addWidget(self.reset_model_btn)

        self.measure_btn = QPushButton("测距")
        self.measure_btn.setCheckable(True)
        self.measure_btn.clicked.connect(self.toggle_measure)
        button_row.addWidget(self.measure_btn)
        button_row.addStretch()
        layout.addLayout(button_row)

        self.model_label = QLabel("未加载模型")
        self.model_label.setWordWrap(True)
        layout.addWidget(self.model_label)

        if qtViewer3d is not None:
            self.canvas = qtViewer3d(self)
            # fix
            self.canvas.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Expanding)
            self.canvas.setMinimumSize(0,0)
            # fix
            layout.addWidget(self.canvas, 1)
            self.canvas.InitDriver()
            self.display = self.canvas._display
            self.display.register_select_callback(self.on_vertex_selected)
        else:
            self.canvas = QLabel(self._occ_missing_message())
            self.canvas.setAlignment(Qt.AlignCenter)
            self.canvas.setWordWrap(True)
            self.canvas.setStyleSheet("background-color: #303030; color: white; font-size: 16px; padding: 18px;")
 
            layout.addWidget(self.canvas, 1)
            self.display = None

        return panel

    def _group_names(self) -> List[str]:
        names: List[str] = []
        for param in PARAM_DEFS:
            if param.group not in names:
                names.append(param.group)
        return names

    def _make_item(self, text: Any, editable: bool) -> QTableWidgetItem:
        item = QTableWidgetItem(value_to_text(text))
        item.setTextAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        if not editable:
            item.setFlags(item.flags() & ~Qt.ItemIsEditable)
        return item

    def _format_split_values(self, values: Optional[List[Any]]) -> str:
        if values is None:
            return ""
        return ", ".join(value_to_text(value) for value in values)

    def _set_tab_accessible(self, index: int, accessible: bool) -> None:
        if hasattr(self.tabs, "setTabVisible"):
            self.tabs.setTabVisible(index, accessible)
        self.tabs.setTabEnabled(index, accessible)

    def _apply_stage_visibility(self) -> None:
        for group, index in self.group_tab_indexes.items():
            accessible = self.global_params_confirmed or group == self.GLOBAL_GROUP
            self._set_tab_accessible(index, accessible)

        global_index = self.group_tab_indexes.get(self.GLOBAL_GROUP)
        if not self.global_params_confirmed and global_index is not None:
            self.tabs.setCurrentIndex(global_index)

        if self.confirm_global_btn is not None:
            self.confirm_global_btn.setEnabled(not self.global_params_confirmed)
        if self.rollback_global_btn is not None:
            self.rollback_global_btn.setEnabled(self.global_params_confirmed)
        if self.generate_igs_btn is not None:
            self.generate_igs_btn.setEnabled(self.global_params_confirmed)

        self._set_global_group_editable(not self.global_params_confirmed)

    def _set_global_group_editable(self, editable: bool) -> None:
        for binding in self.bindings.values():
            if binding.param.group != self.GLOBAL_GROUP:
                continue
            item = binding.table.item(binding.row, 3)
            if editable:
                item.setFlags(item.flags() | Qt.ItemIsEditable)
            else:
                item.setFlags(item.flags() & ~Qt.ItemIsEditable)

    def _apply_dynamic_list_count(self, count: int, preserve_existing: bool = False) -> None:
        if not preserve_existing or not any(self.cascade_segments.get(key) for key in self.DYNAMIC_LIST_PARAM_KEYS):
            self._initialize_cascade_segments(count)
        self.suppress_table_updates = True
        try:
            for key in self.DYNAMIC_LIST_PARAM_KEYS:
                binding = self.bindings.get(key)
                if binding is None:
                    raise KeyError(f"未找到动态参数：{key}")

                table = binding.table
                row = binding.row

                if preserve_existing and key in self.cascade_segments and self.cascade_segments[key]:
                    existing_segments = self.cascade_segments[key]
                    existing_count = len(existing_segments)
                    table.item(row, 4).setText(value_to_text(existing_count))
                    table.item(row, 5).setText(f"{existing_count} 组分段，点击按钮编辑")
                    continue

                base_text = table.item(row, 3).text().strip() or binding.param.default
                values = [parse_scalar(base_text) for _ in range(count)]
                table.item(row, 4).setText(value_to_text(count))
                table.item(row, 5).setText(self._format_split_values(values))
        finally:
            self.suppress_table_updates = False

    def _make_default_cascade_segment(self, param: ParamDef) -> Dict[str, Any]:
        return {
            "参数值": parse_scalar(param.default),
            "均分数量": parse_scalar(param.split_count),
            "数值列表": (
                None
                if param.split_values is None
                else [parse_scalar(value_to_text(value)) for value in param.split_values]
            ),
        }

    def _initialize_cascade_segments(self, count: Optional[int] = None) -> None:
        segment_count = count if count is not None else self.DEFAULT_CASCADE_COUNT
        old_suppress = self.suppress_table_updates
        self.suppress_table_updates = True
        try:
            for key in self.DYNAMIC_LIST_PARAM_KEYS:
                binding = self.bindings.get(key)
                if binding is None:
                    continue
                template = self._make_default_cascade_segment(binding.param)
                self.cascade_segments[key] = [
                    {
                        "参数值": template["参数值"],
                        "均分数量": template["均分数量"],
                        "数值列表": (
                            None
                            if template["数值列表"] is None
                            else list(template["数值列表"])
                        ),
                    }
                    for _ in range(segment_count)
                ]
                self._update_cascade_summary(key)
        finally:
            self.suppress_table_updates = old_suppress

    def _update_cascade_summary(self, key: str) -> None:
        binding = self.bindings.get(key)
        if binding is None:
            return

        segments = self.cascade_segments.get(key, [])
        table = binding.table
        row = binding.row
        table.item(row, 4).setText(value_to_text(len(segments)))
        table.item(row, 5).setText(f"{len(segments)} 组分段，点击按钮编辑")
        button = self.cascade_buttons.get(key)
        if button is not None:
            button.setText(f"编辑分段（{len(segments)} 组）")

    def edit_cascade_segments(self, key: str) -> None:
        binding = self.bindings.get(key)
        if binding is None:
            return

        if key not in self.cascade_segments:
            self._initialize_cascade_segments(self.current_x_list_count)

        original_segments = copy.deepcopy(self.cascade_segments.get(key, []))

        def apply_preview_segments(updated_segments: List[Dict[str, Any]]) -> None:
            # print('apply_preview_segments')
            self.cascade_segments[key] = updated_segments
            self._update_cascade_summary(key)
            calculated = self._refresh_calculated_values_from_edit()
            return calculated


        updated_segments = edit_cascade_segments_dialog(
            self,
            key,
            f"编辑分段：{binding.param.name}",
            self.cascade_segments.get(key, []),
            on_segments_changed=apply_preview_segments,
        )
        if updated_segments is None:
            self.cascade_segments[key] = original_segments
            self._update_cascade_summary(key)
            # print('edit_cascade_segments')
            self._refresh_calculated_values_from_edit()
            return

        self.cascade_segments[key] = updated_segments
        self._update_cascade_summary(key)
        self._refresh_calculated_values_from_edit()



    def _apply_flat_values_to_table(self, values: Dict[str, Any]) -> None:
        self.suppress_table_updates = True
        try:
            for key, value in values.items():
                if key.endswith("_分段列表"):
                    param_key = key[: -len("_分段列表")]
                    if isinstance(value, list):
                        self.cascade_segments[param_key] = value
                        self._update_cascade_summary(param_key)
                    else:
                        self.append_status(f"忽略无效分段列表：{key}")
                    continue
                if key.endswith("_均分数量"):
                    param_key = key[: -len("_均分数量")]
                    column = 4
                elif key.endswith("_数值列表"):
                    param_key = key[: -len("_数值列表")]
                    column = 5
                else:
                    param_key = key
                    column = 3

                binding = self.bindings.get(param_key)
                if binding is None:
                    self.append_status(f"忽略未知初始化参数：{key}")
                    continue
                binding.table.item(binding.row, column).setText(value_to_text(value))
            # print('_apply_flat_values_to_table success')

        except Exception as e:
            # print('_apply_flat_values_to_table error')
            print(str(e))
        finally:
            self.suppress_table_updates = False

    def _calculate_initial_values(self, x_list_count: Optional[int] = None) -> Dict[str, Any]:
        # print('_calculate_initial_values')
        func = globals().get("calculate_initial_param_values")
        if not callable(func):
            try:
                from .custom_rules import calculate_initial_param_values as func
            except Exception:
                func = None
        if not callable(func):
            return {}

        data, errors = self.collect_json_data()
        # print('-'*50)
        # print('data before _calculate_initial_values')
        # print(data)
        # print('-'*50)
        # if errors:
        #     print(str(errors))
        #     raise ValueError("\n".join(errors))
        calculated = func(data=data, x_list_count=x_list_count)

        # print('-'*50)
        # print('data after _calculate_initial_values')
        # print(calculated)
        # print('-'*50)

        if 'z_list' in calculated:
            self.z_list = calculated['z_list']
            self.y_list = calculated['y_list']
        if calculated is None:
            return {}
        if not isinstance(calculated, dict):
            raise TypeError("calculate_initial_param_values 必须返回 dict 或 None。")
        return calculated

    def _apply_calculated_initial_values(self, x_list_count: Optional[int] = None) -> None:
        # print('_apply_calculated_initial_values')
        calculated = self._calculate_initial_values(x_list_count=x_list_count)
        if not calculated:
            return

        self._apply_flat_values_to_table(calculated)
        self.append_status(f"已应用 {len(calculated)} 个计算初始化参数。")
        return calculated

    def _refresh_calculated_values_from_edit(self) -> None:
        try:
            # print('_refresh_calculated_values_from_edit')
            calculated = self._apply_calculated_initial_values(self.current_x_list_count)

            return calculated
        except Exception as exc:
            # Editing a cell can temporarily make the table invalid; wait for the next valid edit.
            _ = exc

    def on_table_item_changed(self, item: QTableWidgetItem) -> None:
        if self.suppress_table_updates or item.column() not in {3, 4, 5}:
            return
        # print('on_table_item_changed')
        self._refresh_calculated_values_from_edit()

    def _reset_dynamic_list_rows(self) -> None:
        self.suppress_table_updates = True
        try:
            for key in self.DYNAMIC_LIST_PARAM_KEYS:
                binding = self.bindings.get(key)
                if binding is None:
                    continue
                param = binding.param
                table = binding.table
                row = binding.row
                table.item(row, 4).setText(param.split_count if param.split else "")
                table.item(row, 5).setText(self._format_split_values(param.split_values) if param.split else "")
        finally:
            self.suppress_table_updates = False
        self._initialize_cascade_segments(self.DEFAULT_CASCADE_COUNT)


    def preprocess(self, data) -> None:
        self.preprocess_thread = QThread(self)
        self.preprocess_worker = PreprocessWorker(data)
        self.preprocess_worker.moveToThread(self.preprocess_thread)

        self.preprocess_thread.started.connect(self.preprocess_worker.run)
        self.preprocess_worker.status.connect(self.append_status)
        self.preprocess_worker.failed.connect(self.append_status)
        self.preprocess_worker.finished.connect(self.preprocess_thread.quit)
        self.preprocess_worker.finished.connect(self.preprocess_worker.deleteLater)
        self.preprocess_thread.finished.connect(self.preprocess_thread.deleteLater)
        self.preprocess_thread.finished.connect(self._on_preprocess_finished)
        self.preprocess_thread.start()


    def confirm_global_params(self) -> None:
        _data, errors = self.collect_json_data()
        # print(_data)
        if errors:
            QMessageBox.warning(self, "参数校验失败", "\n".join(errors))
            return

        try:
            # TODO
            # 解析舱壁位置， 生成台阶面
            self.preprocess(_data)

            data_root = 'data'
            x_list_json = os.path.join(data_root, 'x_list.json')
            with open(x_list_json, 'r', encoding='utf-8') as f:
                tmp_data = json.load(f)
            dynamic_count = len(tmp_data)
            self.current_x_list_count = dynamic_count
            if dynamic_count is not None:
                self._apply_dynamic_list_count(dynamic_count, preserve_existing=True)


            self._apply_calculated_initial_values(x_list_count=dynamic_count)
           
        except Exception as exc:
            self.current_x_list_count = None
            QMessageBox.warning(self, "0 组参数确认失败", str(exc))
            self.append_status(f"0 组参数确认失败：{exc}")
            return

        self.global_params_confirmed = True
        self._apply_stage_visibility()
        self.append_status("已确认 0 组参数，后续参数表已开放。")

    def rollback_global_params(self) -> None:
        self.global_params_confirmed = False
        self.current_x_list_count = None
        self._reset_dynamic_list_rows()
        self._apply_stage_visibility()
        self.append_status("已回退到 0 组参数，可重新修改并确认。")

    def _occ_missing_message(self) -> str:
        detail = value_to_text(OCC_IMPORT_ERROR)
        if detail:
            return f"未安装或无法加载 pythonocc-core，参数编辑仍可使用。\n\n导入错误：{detail}"
        return "未安装 pythonocc-core，参数编辑仍可使用。"

    def open_json(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "打开 JSON", os.getcwd(), "JSON Files (*.json);;All Files (*)")
        if not path:
            return

        try:
            with open(path, "r", encoding="utf-8") as handle:
                data = json.load(handle)
        except Exception as exc:
            QMessageBox.critical(self, "打开失败", f"无法读取 JSON：\n{exc}")
            return

        if not isinstance(data, dict):
            QMessageBox.warning(self, "格式错误", "JSON 顶层必须是对象。")
            return

        self.load_json_data(data)
        self.cabin_targets = {}
        self.cabin_source_path = ""
        self.global_params_confirmed = False
        self._apply_stage_visibility()
        self.json_path = path
        self.append_status(f"已导入 JSON：{path}")

    def save_json(self) -> None:
        data, errors = self.collect_json_data()
        if errors:
            QMessageBox.warning(self, "参数校验失败", "\n".join(errors))
            return

        path, _ = QFileDialog.getSaveFileName(self, "保存 JSON", os.getcwd(), "JSON Files (*.json);;All Files (*)")
        if not path:
            return
        if not path.lower().endswith(".json"):
            path += ".json"

        try:
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(data, handle, ensure_ascii=False, indent=2)
        except Exception as exc:
            QMessageBox.critical(self, "保存失败", f"无法写入 JSON：\n{exc}")
            return

        self.json_path = path
        self.append_status(f"已保存 JSON：{path}")

    def _save_current_json_for_generation(self) -> Optional[str]:
        data, errors = self.collect_json_data()
        if errors:
            QMessageBox.warning(self, "参数校验失败", "\n".join(errors))
            return None


        data['z_list'] = self.z_list
        data['y_list'] = self.y_list
        path = self.json_path
        if not path:
            path, _ = QFileDialog.getSaveFileName(
                self,
                "保存生成参数 JSON",
                os.getcwd(),
                "JSON Files (*.json);;All Files (*)",
            )
            if not path:
                return None
            if not path.lower().endswith(".json"):
                path += ".json"

        try:
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(data, handle, ensure_ascii=False, indent=2)
        except Exception as exc:
            QMessageBox.critical(self, "保存失败", f"无法写入 JSON：\n{exc}")
            return None

        self.json_path = path
        self.append_status(f"已保存 JSON：{path}")
        return path

    def edit_cabin_planes(self) -> None:
        data, errors = self.collect_json_data()
        if errors:
            QMessageBox.warning(self, "参数校验失败", "\n".join(errors))
            return
        source = str(data.get("0.14_舱室初始模型", "") or "").strip()
        if not source:
            source, _ = QFileDialog.getOpenFileName(
                self, "选择 0.14 舱室初始模型", os.getcwd(),
                "OCX XML (*.3docx *.ocx *.xml);;IGES (*.igs *.iges);;All Files (*)")
            if not source:
                return
            self.set_cabin_source_value(source)
        try:
            source_path = Path(source).expanduser()
            if not source_path.is_absolute() and self.json_path:
                source_path = (Path(self.json_path).resolve().parent / source_path).resolve()
            reuse_targets = self.cabin_targets if (
                self.cabin_source_path
                and Path(self.cabin_source_path).expanduser().resolve() == source_path.resolve()
                and self.cabin_source_sha256 == hashlib.sha256(source_path.read_bytes()).hexdigest()
            ) else None
            # 把当前方案参数一起传给 v5 对话框：打开时即按 0.14 的原始坐标
            # 自动匹配新方案目标，用户只需要在需要时手工覆盖。
            scheme = dict(data)
            scheme['z_list'] = getattr(self, 'z_list', [])
            scheme['y_list'] = getattr(self, 'y_list', [])
            hull_half_breadth = resolve_hull_half_breadth(data, self.json_path)
            if hull_half_breadth is not None:
                scheme['hull_half_breadth'] = hull_half_breadth
            dialog = CabinPlaneDialog(self, str(source_path), reuse_targets, scheme=scheme)
            if dialog.exec_() == dialog.Accepted:
                source_path = dialog.model.source
                self.set_cabin_source_value(str(source_path))
                self.cabin_targets = dialog.selected_targets()
                self.cabin_source_sha256 = hashlib.sha256(source_path.read_bytes()).hexdigest()
                if self.cabin_targets:
                    self.append_status(
                        f"已保存 {len(self.cabin_targets)} 项手工 v5 舱室目标；"
                        "其余平面在整船生成时按当前方案自动匹配。")
                else:
                    self.append_status(
                        "未设置手工 v5 目标；整船生成时将按当前方案自动匹配 0.14 舱室平面。")
        except Exception as exc:
            QMessageBox.critical(self, "舱室模型读取失败", str(exc))

    def choose_water_tank_source(self) -> None:
        source, _ = QFileDialog.getOpenFileName(
            self, "选择 0.15 水舱模型", os.getcwd(), "IGES (*.igs *.iges)")
        if source:
            binding = self.bindings["0.15_水舱文件位置"]
            binding.table.item(binding.row, 3).setText(source)

    def choose_cabin_source(self) -> None:
        source, _ = QFileDialog.getOpenFileName(
            self, "选择 0.14 舱室初始模型", os.getcwd(),
            "OCX XML (*.3docx *.ocx *.xml);;IGES (*.igs *.iges);;All Files (*)")
        if not source:
            return
        self.set_cabin_source_value(source)

    def set_cabin_source_value(self, source: str) -> None:
        binding = self.bindings["0.14_舱室初始模型"]
        binding.table.item(binding.row, 3).setText(source)
        if source != self.cabin_source_path:
            self.cabin_targets = {}
            self.cabin_source_path = source
            self.cabin_source_sha256 = ""
        self.cabin_source_path = source
        self.append_status(f"已选择 0.14 舱室模型：{source}")

    def generate_igs(self) -> None:
        if not self.global_params_confirmed:
            QMessageBox.information(self, "请先确认 0 组参数", "请先点击“确定 0 组参数”，再生成 IGS。")
            return
        if self.generate_thread is not None and self.generate_thread.isRunning():
            self.append_status("生成任务正在运行，请等待完成。")
            return

        path = self._save_current_json_for_generation()
        if not path:
            return

        data, _ = self.collect_json_data()
        source = str(data.get("0.14_舱室初始模型", "") or "").strip()
        if not source:
            QMessageBox.warning(self, "缺少舱室模型", "请先设置 0.14 舱室初始模型。")
            return
        try:
            # from pathlib import Path
            source_path = Path(source).expanduser()
            if not source_path.is_absolute():
                source_path = (Path(path).resolve().parent / source_path).resolve()
            if not source_path.is_file():
                QMessageBox.warning(self, "舱室模型不存在", str(source_path))
                return
            if self.cabin_targets and (
                not self.cabin_source_path
                or source_path != Path(self.cabin_source_path).expanduser().resolve()
                or hashlib.sha256(source_path.read_bytes()).hexdigest() != self.cabin_source_sha256
            ):
                self.cabin_targets = {}
                self.append_status("0.14 模型已变化，旧的手工平面目标已清除；继续按当前方案自动生成。")
        except Exception as exc:
            QMessageBox.critical(self, "舱室参数无效", str(exc))
            return

        if self.generate_igs_btn is not None:
            self.generate_igs_btn.setEnabled(False)

        self.generate_thread = QThread(self)
        self.generate_worker = GenerateIgsWorker(path, self.cabin_targets)
        self.generate_worker.moveToThread(self.generate_thread)

        self.generate_thread.started.connect(self.generate_worker.run)
        self.generate_worker.status.connect(self.append_status)
        self.generate_worker.failed.connect(self.append_status)
        self.generate_worker.finished.connect(self.generate_thread.quit)
        self.generate_worker.finished.connect(self.generate_worker.deleteLater)
        self.generate_thread.finished.connect(self.generate_thread.deleteLater)
        self.generate_thread.finished.connect(self._on_generate_igs_finished)
        self.generate_thread.start()


    def _on_preprocess_finished(self) -> None:
        self._apply_stage_visibility()
        self.preprocess_thread = None
        self.preprocess_worker = None

    def _on_generate_igs_finished(self) -> None:
        self._apply_stage_visibility()
        self.generate_thread = None
        self.generate_worker = None


    def restore_defaults(self, show_message: bool = True) -> None:
        self.suppress_table_updates = True
        try:
            for binding in self.bindings.values():
                param = binding.param
                table = binding.table
                row = binding.row
                table.item(row, 3).setText(param.default)
                table.item(row, 4).setText(param.split_count if param.split else "")
                table.item(row, 5).setText(self._format_split_values(param.split_values) if param.split else "")
        finally:
            self.suppress_table_updates = False
        self.cabin_targets = {}
        self.cabin_source_path = ""
        self.cabin_source_sha256 = ""
        self.extra_json_data = {}
        self.current_x_list_count = None
        self._initialize_cascade_segments(self.DEFAULT_CASCADE_COUNT)
        try:
            self._apply_calculated_initial_values()
        except Exception as exc:
            self.append_status(f"计算初始化参数失败：{exc}")
        self.global_params_confirmed = False
        self._apply_stage_visibility()
        if show_message:
            self.append_status("已恢复所有参数默认值。")

    def load_json_data(self, data: Dict[str, Any]) -> None:
        self.restore_defaults(show_message=False)
        self.cabin_targets = {}
        self.cabin_source_path = ""
        self.cabin_source_sha256 = ""
        known = set(self.bindings) | {"z_list", "y_list"}
        for key, binding in self.bindings.items():
            if binding.param.split:
                known.update({f"{key}_均分数量", f"{key}_数值列表", f"{key}_分段列表"})
        self.extra_json_data = {key: value for key, value in data.items()
                                if key not in known}
        self.suppress_table_updates = True
        try:
            for key, binding in self.bindings.items():
                table = binding.table
                row = binding.row
                param = binding.param
                if key in data:
                    table.item(row, 3).setText(value_to_text(data[key]))
                if param.split:
                    count_key = f"{key}_均分数量"
                    values_key = f"{key}_数值列表"
                    cascade_key = f"{key}_分段列表"
                    if count_key in data:
                        table.item(row, 4).setText(value_to_text(data[count_key]))
                    if values_key in data:
                        table.item(row, 5).setText(value_to_text(data[values_key]))
                    if cascade_key in data and isinstance(data[cascade_key], list):
                        self.cascade_segments[key] = data[cascade_key]
                        self._update_cascade_summary(key)
        finally:
            self.suppress_table_updates = False

    # TODO
    # 需要处理errors，之前continue      进不了参数更新
    def collect_json_data(self) -> Tuple[Dict[str, Any], List[str]]:
        result: Dict[str, Any] = dict(self.extra_json_data)
        errors: List[str] = []

        for key, binding in self.bindings.items():
            table = binding.table
            row = binding.row
            param = binding.param
            current_text = table.item(row, 3).text().strip()
            result[key] = parse_scalar(current_text)

            if not param.split:
                continue

            if key in self.DYNAMIC_LIST_PARAM_KEYS:
                segments = self.cascade_segments.get(key, [])
                result[f"{key}_均分数量"] = len(segments)
                result[f"{key}_数值列表"] = [segment.get("参数值", "") for segment in segments]
                result[f"{key}_分段列表"] = segments

                for index, segment in enumerate(segments, start=1):
                    segment_count = segment.get("均分数量", "")
                    segment_values = segment.get("数值列表")
                    if segment_count == "" or segment_count is None:
                        if segment_values is not None:
                            segment["均分数量"] = len(segment_values)
                        continue
                    if not isinstance(segment_count, int):
                        errors.append(f"{key} 第 {index} 组：均分数量必须是整数。")
                        # continue
                    if segment_count < 0:
                        errors.append(f"{key} 第 {index} 组：均分数量不能为负数。")
                        # continue
                    if segment_values is not None and len(segment_values) != segment_count:
                        errors.append(
                            f"{key} 第 {index} 组：数值列表长度为 {len(segment_values)}，"
                            f"与均分数量 {segment_count} 不一致。"
                        )
                continue

            count_text = table.item(row, 4).text().strip()
            values_text = table.item(row, 5).text().strip()
            values = parse_value_list(values_text)
            count: Any = ""


            if count_text:
                if not INTEGER_RE.fullmatch(count_text):
                    errors.append(f"{key}：均分数量必须是整数。")
                    # continue
                count = int(count_text)
                if count < 0:
                    errors.append(f"{key}：均分数量不能为负数。")
                    # continue
                if values is not None and len(values) != count:
                    errors.append(f"{key}：数值列表长度为 {len(values)}，与均分数量 {count} 不一致。")
                    # continue
            elif values is not None:
                count = len(values)

            result[f"{key}_均分数量"] = count
            result[f"{key}_数值列表"] = values

        return result, errors

    def open_model(self) -> None:
        if self.display is None:
            QMessageBox.information(self, "OCC 不可用", self._occ_missing_message())
            return

        path, _ = QFileDialog.getOpenFileName(
            self,
            "打开模型",
            os.getcwd(),
            "CAD Models (*.igs *.iges *.step *.stp);;All Files (*)",
        )
        if not path:
            return

        self.load_model(path)

    def load_model(self, path: str) -> None:
        if self.display is None:
            return

        extension = os.path.splitext(path)[1].lower()
        try:
            if extension in {".igs", ".iges"}:
                reader = IGESControl_Reader()
                status = reader.ReadFile(path)
                ok = status == 1
            elif extension in {".step", ".stp"}:
                reader = STEPControl_Reader()
                status = reader.ReadFile(path)
                ok = status == IFSelect_RetDone
            else:
                QMessageBox.warning(self, "格式不支持", "仅支持 .igs/.iges/.step/.stp 文件。")
                return

            if not ok:
                QMessageBox.warning(self, "读取失败", "模型文件读取失败。")
                return

            reader.TransferRoots()
            self.current_shape = reader.OneShape()
            self.current_model_path = path
            self.display.EraseAll()
            self.display.DisplayShape(self.current_shape, update=True)
            self.display.FitAll()
            self.display.SetSelectionModeShape()
            self.measure_btn.setChecked(False)
            self.picked_points = []
            self.model_label.setText(f"当前模型：{os.path.basename(path)}")
            self.append_status(f"已加载模型：{path}")
        except Exception as exc:
            QMessageBox.critical(self, "加载失败", f"加载模型时出错：\n{exc}")

    def reset_view(self) -> None:
        if self.display is None:
            QMessageBox.information(self, "OCC 不可用", self._occ_missing_message())
            return
        if self.current_shape is None:
            self.append_status("尚未加载模型。")
            return

        self.display.EraseAll()
        self.display.DisplayShape(self.current_shape, update=True)
        self.display.FitAll()
        self.display.SetSelectionModeShape()
        self.measure_btn.setChecked(False)
        self.picked_points = []
        self.append_status("已重置模型视图。")

    def toggle_measure(self) -> None:
        if self.display is None:
            self.measure_btn.setChecked(False)
            QMessageBox.information(self, "OCC 不可用", self._occ_missing_message())
            return
        if self.current_shape is None:
            self.measure_btn.setChecked(False)
            self.append_status("请先加载模型再测距。")
            return

        self.picked_points = []
        self.display.Context.ClearSelected(True)
        if self.measure_btn.isChecked():
            self.display.SetSelectionModeVertex()
            self.append_status("测距模式：请连续选择两个顶点。")
        else:
            self.display.SetSelectionModeShape()
            self.append_status("已退出测距模式。")

    def on_vertex_selected(self, shapes: List[Any], *args: Any) -> None:
        if self.display is None or not self.measure_btn.isChecked():
            return

        for shape in shapes:
            try:
                if shape.ShapeType() != TopAbs_VERTEX:
                    continue
                point = BRep_Tool.Pnt(topods.Vertex(shape))
                self.picked_points.append(point)
                self.append_status(f"已选择点：({point.X():.1f}, {point.Y():.1f}, {point.Z():.1f})")
                if len(self.picked_points) == 2:
                    first, second = self.picked_points
                    distance = first.Distance(second)
                    self.append_status(f"测距结果：{distance:.2f} mm")
                    self.picked_points = []
            except Exception as exc:
                self.append_status(f"测距选择失败：{exc}")

    def append_status(self, text: str) -> None:
        self.status_output.append(text)
        self.status_output.verticalScrollBar().setValue(self.status_output.verticalScrollBar().maximum())

    # fix
    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "display") and self.display:
            try:
                self.display.View.MustBeResized()
            except Exception:
                pass



def main() -> int:
    import sys
    import traceback
    def excepthook(exc_type, exc_value, exc_tb):
        traceback.print_exception(exc_type, exc_value, exc_tb)
    sys.excepthook = excepthook
    app = QApplication(sys.argv)
    window = ParameterGUI()
    window.show()
    return app.exec_()
