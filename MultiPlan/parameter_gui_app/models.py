from dataclasses import dataclass
from typing import Any, List, Optional

from PyQt5.QtWidgets import QTableWidget


@dataclass
class ParamDef:
    group: str
    serial: str
    name: str
    symbol: str
    default: str
    requirement: str
    remark: str = ""
    split: bool = False
    split_count: str = ""
    split_values: Optional[List[Any]] = None
    key: str = ""


@dataclass
class RowBinding:
    param: ParamDef
    table: QTableWidget
    row: int
