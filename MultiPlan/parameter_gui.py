# -*- coding: utf-8 -*-
import os
import sys
from pathlib import Path

# 货舱流程和方案里的相对路径（如 data\xxx.xlsx）都相对本文件所在的 MultiPlan/ 目录。
# 从别的目录启动（例如 VS Code 打开的是上一级文件夹）时也切回这里。
PROJECT_ROOT = Path(__file__).resolve().parent
os.chdir(PROJECT_ROOT)
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from parameter_gui_app.main_window import ParameterGUI, main


if __name__ == "__main__":
    raise SystemExit(main())
