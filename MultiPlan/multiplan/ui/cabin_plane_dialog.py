"""PyQt plane editor adapted from the v5 cargo-hold GUI."""
from __future__ import annotations

import math
from pathlib import Path

from PyQt5.QtCore import Qt, QObject, QThread, pyqtSignal
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QComboBox, QDialog, QFileDialog, QHBoxLayout, QHeaderView, QLabel,
    QLineEdit, QMessageBox, QPushButton, QTableWidget, QTableWidgetItem,
    QVBoxLayout,
)

from multiplan.cargo.cabin.service import build_gui_cabin_targets, generate_model, inspect_model, validate_targets


def coordinate_text(row):
    value = row.original_mm
    if not row.editable:
        return format(value, ".12g")
    return str(int(value)) if value.is_integer() else str(value)


class _CabinGenerateWorker(QObject):
    done = pyqtSignal(object)
    failed = pyqtSignal(str)
    finished = pyqtSignal()

    def __init__(self, model, targets, output):
        super().__init__()
        self.model, self.targets, self.output = model, targets, output

    def run(self):
        try:
            self.done.emit(generate_model(self.model, self.targets, self.output,
                                          allow_auto=True))
        except Exception as exc:
            self.failed.emit(str(exc))
        finally:
            self.finished.emit()


class CabinPlaneDialog(QDialog):
    """The v5 per-plane target workflow, embedded in the framework GUI."""

    def __init__(self, parent=None, source="", saved_targets=None, scheme=None):
        super().__init__(parent)
        self.setWindowTitle("舱室平面参数（v5）")
        self.resize(1050, 650)
        self.model = None
        self.rows = {}
        self.targets = {}
        self.auto_targets = {}
        self.manual_targets = {}
        self.auto_note = ""
        self.scheme = dict(scheme or {})
        self.active_key = None
        self._loading = False
        self.thread = None
        self._build()
        self.target_edit.textChanged.connect(self._edit_target)
        self.axis_filter.currentTextChanged.connect(self._populate)
        if source:
            self.load_source(source, saved_targets)

    def _build(self):
        root = QVBoxLayout(self)
        row = QHBoxLayout()
        self.source_edit = QLineEdit()
        self.source_edit.setReadOnly(True)
        browse = QPushButton("加载 0.14 舱室模型…")
        browse.clicked.connect(self._choose_source)
        row.addWidget(browse)
        row.addWidget(self.source_edit, 1)
        root.addLayout(row)

        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("方向"))
        self.axis_filter = QComboBox()
        self.axis_filter.addItems(["全部", "Z", "Y"])
        self.count_label = QLabel()
        self.reset_button = QPushButton("恢复初始值")
        self.reset_button.clicked.connect(self.reset_targets)
        toolbar.addWidget(self.axis_filter)
        toolbar.addWidget(self.count_label, 1)
        toolbar.addWidget(self.reset_button)
        root.addLayout(toolbar)

        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(["方向", "初始值 / mm", "目标值 / mm", "面数", "说明"])
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setSelectionMode(QTableWidget.SingleSelection)
        self.table.setAlternatingRowColors(True)
        self.table.verticalHeader().setVisible(False)
        header = self.table.horizontalHeader()
        for col in range(4):
            header.setSectionResizeMode(col, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.Stretch)
        self.table.itemSelectionChanged.connect(self._select)
        root.addWidget(self.table, 1)

        edit_row = QHBoxLayout()
        self.selection_label = QLabel("选择平面后编辑目标坐标")
        self.selection_label.setMinimumWidth(300)
        self.target_edit = QLineEdit()
        self.target_edit.setPlaceholderText("目标坐标（mm）")
        self.target_edit.setEnabled(False)
        edit_row.addWidget(self.selection_label)
        edit_row.addWidget(QLabel("目标坐标（mm）"))
        edit_row.addWidget(self.target_edit)
        root.addLayout(edit_row)
        self.status_label = QLabel("加载模型后，所有目标值默认为初始值。未修改平面保持不变。")
        self.status_label.setWordWrap(True)
        root.addWidget(self.status_label)

        output_row = QHBoxLayout()
        self.output_edit = QLineEdit()
        output_row.addWidget(QLabel("IGES 输出"))
        output_row.addWidget(self.output_edit, 1)
        output_browse = QPushButton("选择位置…")
        output_browse.clicked.connect(self._choose_output)
        output_row.addWidget(output_browse)
        root.addLayout(output_row)

        buttons = QHBoxLayout()
        buttons.addStretch(1)
        self.generate_button = QPushButton("单独生成 IGES + OCX")
        self.generate_button.clicked.connect(self.generate_standalone)
        cancel = QPushButton("取消")
        cancel.clicked.connect(self.reject)
        self.apply_button = QPushButton("应用到整船生成")
        self.apply_button.clicked.connect(self._accept_targets)
        buttons.addWidget(self.generate_button)
        buttons.addWidget(cancel)
        buttons.addWidget(self.apply_button)
        root.addLayout(buttons)

    def _choose_source(self):
        filename, _ = QFileDialog.getOpenFileName(
            self, "选择原始舱室模型", "",
            "OCX XML (*.3docx *.ocx *.xml);;IGES (*.igs *.iges);;所有文件 (*)")
        if filename:
            try:
                self.load_source(filename)
            except Exception as exc:
                QMessageBox.critical(self, "舱室模型读取失败", str(exc), parent=self)

    def load_source(self, source, saved_targets=None):
        model = inspect_model(source)
        self.model = model
        self.rows = {row.key: row for row in model.planes}
        self._load_auto_targets()
        self.manual_targets = {}
        if saved_targets:
            for key, value in saved_targets.items():
                if key in self.rows and self.rows[key].editable:
                    if self.auto_targets.get(key) == str(value):
                        continue
                    self.manual_targets[key] = str(value)
        self.targets = {row.key: coordinate_text(row) for row in model.planes}
        for key, value in self.auto_targets.items():
            self.targets[key] = value
        for key, value in self.manual_targets.items():
            self.targets[key] = value
        self.source_edit.setText(str(model.source))
        if not self.output_edit.text():
            self.output_edit.setText(str(Path.cwd() / "data" / "cargo_hold_modified.igs"))
        note = f" {self.auto_note}。" if self.auto_note else ""
        self.status_label.setText(
            f"解析完成：{model.compartment_count} 个舱室，{model.face_count} 个面。{note}"
            "蓝色为按当前方案自动匹配的目标，可在下方手动覆盖；未修改时直接按自动目标生成。")
        self._populate()

    def _load_auto_targets(self):
        """把多方案参数直接嫁接到 v5 平面目标，作为对话框的默认值。"""
        self.auto_targets = {}
        self.auto_note = ""
        if self.model is None or not self.scheme:
            return
        try:
            automatic, messages = build_gui_cabin_targets(self.model, self.scheme)
            self.auto_targets = {key: str(value) for key, value in automatic.items()}
            details = [message for message in messages if '→' in message]
            self.auto_note = f"已按当前方案自动匹配 {len(automatic)} 个平面坐标"
            if details:
                self.auto_note += "：" + "；".join(details[:4])
                if len(details) > 4:
                    self.auto_note += f" 等 {len(details)} 项"
        except Exception as exc:
            self.auto_note = f"按当前方案自动匹配未完成：{exc}"

    def _populate(self):
        self.active_key = None
        self.table.setRowCount(0)
        if self.model is None:
            self.count_label.setText("尚未加载模型")
            return
        for key, row in self.rows.items():
            if self.axis_filter.currentText() not in ("全部", row.axis.upper()):
                continue
            index = self.table.rowCount()
            self.table.insertRow(index)
            values = (row.axis.upper(), coordinate_text(row), self.targets[key],
                      str(row.face_count), row.description)
            for col, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter if col < 4 else Qt.AlignLeft | Qt.AlignVCenter)
                if not row.editable:
                    item.setForeground(QColor("#777777"))
                item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                self.table.setItem(index, col, item)
            if key in self.auto_targets or key in self.manual_targets:
                self.table.item(index, 2).setForeground(QColor("#155da6"))
            self.table.item(index, 0).setData(Qt.UserRole, key)
        editable = sum(row.editable for row in self.rows.values())
        changed = sum(row.editable and self._is_changed(key) for key, row in self.rows.items())
        auto_count = len(self.auto_targets)
        self.count_label.setText(
            f"{editable} 个可修改坐标；已修改 {changed} 项；方案自动匹配 {auto_count} 项")

    def _is_changed(self, key):
        try:
            value = float(self.targets[key])
            return not math.isfinite(value) or value != self.rows[key].original_mm
        except (ValueError, TypeError):
            return True

    def _selected_key(self):
        selected = self.table.selectedItems()
        return selected[0].data(Qt.UserRole) if selected else None

    def _select(self):
        key = self._selected_key()
        self.active_key = key
        self._loading = True
        if key:
            row = self.rows[key]
            self.selection_label.setText(
                f"{row.axis.upper()} 初始值：{coordinate_text(row)} mm\n{row.description}")
            self.target_edit.setText(self.targets[key])
            self.target_edit.setEnabled(row.editable)
            self._loading = False
            return
        else:
            self.selection_label.setText("选择平面后编辑目标坐标")
            self.target_edit.clear()
            self.target_edit.setEnabled(False)
        self._loading = False

    def _edit_target(self, value):
        if self._loading or not self.active_key:
            return
        key = self.active_key
        self.targets[key] = value
        if self.auto_targets.get(key) == str(value):
            self.manual_targets.pop(key, None)
        else:
            self.manual_targets[key] = value
        for index in range(self.table.rowCount()):
            if self.table.item(index, 0).data(Qt.UserRole) == key:
                item = self.table.item(index, 2)
                item.setText(value)
                item.setForeground(QColor("#155da6") if self._is_changed(key) else QColor())
                break
        self._update_count()

    def _update_count(self):
        editable = sum(row.editable for row in self.rows.values())
        changed = sum(row.editable and self._is_changed(key) for key, row in self.rows.items())
        self.count_label.setText(
            f"{editable} 个可修改坐标；已修改 {changed} 项；方案自动匹配 {len(self.auto_targets)} 项")

    def reset_targets(self):
        if self.model is None:
            return
        self.manual_targets = {}
        self.targets = {row.key: coordinate_text(row) for row in self.model.planes}
        for key, value in self.auto_targets.items():
            self.targets[key] = value
        self._populate()
        if self.auto_targets:
            self.status_label.setText("已恢复为当前方案的自动匹配目标；可继续手动覆盖。")
        else:
            self.status_label.setText("已恢复所有平面的初始值。")

    def effective_targets(self):
        """自动匹配 + 手工覆盖，用于单独生成和校验。"""
        targets = dict(self.auto_targets)
        targets.update(self.manual_targets)
        return {key: value for key, value in targets.items()
                if key in self.rows and (self.rows[key].editable or self.rows[key].auto_movable)}

    def _accept_targets(self):
        if self.thread is not None:
            return
        if self.model is None:
            QMessageBox.warning(self, "缺少模型", "请先加载 0.14 舱室初始模型。", parent=self)
            return
        targets = self.effective_targets()
        try:
            validate_targets(self.model, targets, allow_auto=True)
        except Exception as exc:
            QMessageBox.warning(self, "请检查舱室目标坐标", str(exc), parent=self)
            return
        self.accept()

    def selected_targets(self):
        """只返回用户手工覆盖的目标；自动目标在整船生成时重新计算。"""
        if self.model is None:
            return {}
        return {key: value for key, value in self.manual_targets.items()
                if key in self.rows and self.rows[key].editable}

    def _choose_output(self):
        output, _ = QFileDialog.getSaveFileName(
            self, "选择 IGES 输出位置", self.output_edit.text(), "IGES (*.igs *.iges)")
        if output:
            self.output_edit.setText(output)

    def generate_standalone(self):
        if not self.model or self.thread is not None:
            return
        output = Path(self.output_edit.text().strip()).expanduser()
        if output.suffix.lower() not in (".igs", ".iges"):
            QMessageBox.warning(self, "输出路径无效", "请选择 .igs 或 .iges 输出文件。")
            return
        targets = self.effective_targets()
        try:
            validate_targets(self.model, targets, allow_auto=True)
        except Exception as exc:
            QMessageBox.warning(self, "请检查舱室目标坐标", str(exc))
            return
        self.generate_button.setEnabled(False)
        self.apply_button.setEnabled(False)
        self.status_label.setText("正在生成并校验舱室…")
        self.thread = QThread(self)
        self.worker = _CabinGenerateWorker(self.model, targets, output)
        self.worker.moveToThread(self.thread)
        self.thread.started.connect(self.worker.run)
        self.worker.done.connect(self._generated)
        self.worker.failed.connect(self._generation_failed)
        self.worker.finished.connect(self.thread.quit)
        self.worker.finished.connect(self.worker.deleteLater)
        self.thread.finished.connect(self._generation_finished)
        self.thread.start()

    def _generated(self, report):
        self.status_label.setText(f"生成完成：{report['closed_solids']} 个封闭舱室。")
        QMessageBox.information(self, "舱室生成完成", f"IGES：{report['output']}\nOCX：{report['ocx_output']}")

    def _generation_failed(self, error):
        self.status_label.setText("生成失败")
        QMessageBox.critical(self, "舱室生成失败", error)

    def _generation_finished(self):
        self.thread = None
        self.worker = None
        self.generate_button.setEnabled(True)
        self.apply_button.setEnabled(True)

    def reject(self):
        if self.thread is not None:
            QMessageBox.information(self, "任务运行中", "请等待舱室生成完成。")
            return
        super().reject()

    def closeEvent(self, event):
        if self.thread is not None:
            event.ignore()
            QMessageBox.information(self, "任务运行中", "请等待舱室生成完成。")
            return
        super().closeEvent(event)
