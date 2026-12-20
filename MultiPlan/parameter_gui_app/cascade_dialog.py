from typing import Any, Callable, Dict, List, Optional, Tuple

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QHeaderView,
    QLabel,
    QMessageBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from .value_utils import INTEGER_RE, parse_scalar, parse_value_list, value_to_text


def make_table_item(text: Any, editable: bool = True) -> QTableWidgetItem:
    item = QTableWidgetItem(value_to_text(text))
    if not editable:
        item.setFlags(item.flags() & ~Qt.ItemIsEditable)
    return item


def edit_cascade_segments_dialog(
    parent: QWidget,
    key: str,
    title: str,
    segments: List[Dict[str, Any]],
    on_segments_changed: Optional[Callable[[List[Dict[str, Any]]], None]] = None,
) -> Optional[List[Dict[str, Any]]]:
    dialog = QDialog(parent)
    dialog.setWindowTitle(title)
    dialog.resize(760, 420)

    layout = QVBoxLayout(dialog)
    layout.addWidget(QLabel("每一行是一组级联参数：参数值、均分数量、数值列表。"))

    table = QTableWidget(len(segments), 3)
    table.setHorizontalHeaderLabels(["参数值", "均分数量", "数值列表"])
    table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
    table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
    table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)

    for row, segment in enumerate(segments):
        table.setItem(row, 0, make_table_item(segment.get("参数值", ""), editable=True))
        table.setItem(row, 1, make_table_item(segment.get("均分数量", ""), editable=True))
        table.setItem(row, 2, make_table_item(segment.get("数值列表", ""), editable=True))

    if on_segments_changed is not None:
        print('当前级联表修改参数' + str(key))
        def handle_item_changed(_item: QTableWidgetItem) -> None:
            updated_segments, errors = collect_cascade_segments(table)
            # if errors:
            #     return
            calculated = on_segments_changed(updated_segments)
            def fill_table(updated_segments):
                old_blocks = table.blockSignals(True)
                try:
                    table.setRowCount(len(updated_segments))
                    for row, segment in enumerate(updated_segments):
                        table.setItem(row, 0, make_table_item(segment.get("参数值","")))
                        table.setItem(row, 1, make_table_item(segment.get("均分数量","")))
                        table.setItem(row, 2, make_table_item(segment.get("数值列表","")))
                finally:
                    table.blockSignals(old_blocks)

            # TODO
            fill_table(calculated[f"{key}_分段列表"])

        table.itemChanged.connect(handle_item_changed)

    layout.addWidget(table)

    buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addWidget(buttons)

    if dialog.exec_() != QDialog.Accepted:
        return None

    updated_segments, errors = collect_cascade_segments(table)
    if errors:
        QMessageBox.warning(parent, "分段参数校验失败", "\n".join(errors))
        return None
    return updated_segments


def collect_cascade_segments(table: QTableWidget) -> Tuple[List[Dict[str, Any]], List[str]]:
    updated_segments: List[Dict[str, Any]] = []
    errors: List[str] = []

    for row in range(table.rowCount()):
        value_text = table.item(row, 0).text().strip()
        count_text = table.item(row, 1).text().strip()
        values_text = table.item(row, 2).text().strip()
        values = parse_value_list(values_text)
        count: Any = ""

        if count_text:
            if not INTEGER_RE.fullmatch(count_text):
                errors.append(f"第 {row + 1} 组：均分数量必须是整数。")
                # continue
            count = int(count_text)
            if count < 0:
                errors.append(f"第 {row + 1} 组：均分数量不能为负数。")
                # continue
            if values is not None and len(values) != count:
                errors.append(f"第 {row + 1} 组：数值列表长度为 {len(values)}，与均分数量 {count} 不一致。")
                # continue
        elif values is not None:
            count = len(values)

        updated_segments.append(
            {
                "参数值": parse_scalar(value_text),
                "均分数量": count,
                "数值列表": values,
            }
        )

    return updated_segments, errors
