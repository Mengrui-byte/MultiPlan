# MultiPlan 多方案结构生成

用一份方案 JSON 同时驱动货舱和机舱的结构生成，输出 IGES。

代码分三块，互相只通过下面列出的入口调用：

- **货舱**（`MultiPlan/multiplan/cargo/`）：按方案生成横舱壁台阶、Y/Z/X 平面、内舱壁、主甲板、舱口围、内底、顶盖等结构，最后合并成 `finalship.igs`。入口是 `multiplan.cargo.pipeline`，不依赖 Qt。
- **界面**（`MultiPlan/multiplan/ui/`）：PyQt5 参数界面。只负责参数编辑和在后台线程里调用货舱流程、机舱联动。
- **机舱**（`MultiPlan/engine_room/engine_room_intranet_20261217_deck_fr_offline/`）：七层机舱总览，原作者另有代码，使用自带的 H2860 机舱船壳。我们对它的改动记录在该目录下的 `孟睿修改.md`。货舱和界面只通过 `multiplan.engine_room.bridge` 调用它：把方案里两边共用的参数写进机舱 case，再用子进程运行机舱。

## 目录

```
多方案合并/
├── MultiPlan/                      # 项目根：所有命令在这里运行
│   ├── parameter_gui.py            # GUI 入口（也可 python -m multiplan）
│   ├── multiplan/
│   │   ├── paths.py                # 项目根、data/、engine_room/ 路径
│   │   ├── cargo/                  # 货舱（无 Qt）
│   │   │   ├── pipeline.py         # 预处理 + 生成的完整流程
│   │   │   ├── stage_params.py     # 方案参数 → 各阶段入参
│   │   │   ├── layout/             # 配置表、舱段 X、台阶面、Y/Z/X 候选位置、半船宽
│   │   │   ├── geometry/           # IGES 合并、Z 查询、OCX 截面等通用几何
│   │   │   ├── y_planes/           # Y 平面、内舱壁、纵向规则
│   │   │   ├── z_planes/           # Z 平面
│   │   │   ├── maindeck/           # 主甲板
│   │   │   ├── hatch_coaming/      # 舱口围
│   │   │   ├── inner_bottom/       # 内底
│   │   │   ├── top_cover/          # 顶盖
│   │   │   ├── x_frames/           # X 平面（强框、肋板、横舱壁）
│   │   │   └── cabin/              # 舱室几何联动（0.14 舱室模型、0.15 水舱）
│   │   ├── ui/                     # 界面：main_window、workers（Qt 线程外壳）、对话框、参数定义
│   │   └── engine_room/bridge.py   # 方案 → 机舱 case → 子进程运行机舱
│   ├── tests/
│   │   ├── unit/                   # 单元测试，按 cargo / ui / engine_room 分
│   │   ├── fixtures/               # 单元测试用的小数据
│   │   ├── integration/            # 需要 OCC 和真实模型的测试
│   │   └── regression/             # 全流程回归：无界面运行、产物指纹、基线比对
│   ├── schemes/                    # 方案示例（2791、H2873、5 舱）
│   ├── data/                       # 配置表、船壳、水舱；流程的中间文件也写在这里
│   ├── 舱室/compartment/           # 2791、2873 原始舱室模型
│   ├── docs/                       # 货舱说明文档、参考资料
│   └── engine_room/
│       └── engine_room_intranet_20261217_deck_fr_offline/
│           ├── engine_room/        # 机舱流程（python -m engine_room）
│           ├── jicang/             # 机舱几何库、H2860 船壳、开孔
│           ├── cases/              # 机舱 case，engine_room_all_layers.json 是联动模板
│           └── 孟睿修改.md
└── README.md
```

## 环境

需要 Python 3.11，以及能导入 `OCC` 的 pythonocc-core。其他依赖：

```bash
pip install PyQt5 numpy pandas openpyxl shapely tqdm sympy matplotlib
```

本机做法是基于 FreeCAD 自带的 Python（含 pythonocc 7.8.1）建虚拟环境，再补装上面缺的包：

```bash
/Applications/FreeCAD.app/Contents/Resources/bin/python -m venv --system-site-packages .venv
```

```bash
.venv/bin/pip install PyQt5 openpyxl tqdm
```

**OCC 版本注意**：货舱代码里有 9 个文件写的是 `from OCC.Core.TopoDS import Face/Edge/Solid`，这是 pythonocc 7.9 的写法。在 7.8 上导入会失败，等价写法是 `topods.Face(...)` 等。目前请用 7.9，或者自己加兼容处理（`tests/regression/run_headless.py` 开头就是一份只给测试用的兼容映射）。

机舱目录下的 `wheels/` 是内网 Windows 离线安装用的，不入库。离线用法见该目录的 `先读我_离线运行.md`。

## 运行

所有命令都在 `MultiPlan/` 目录下执行，流程按相对路径读写 `data/`，方案里的相对路径也相对这里。

### GUI（货舱 + 机舱）

```bash
python parameter_gui.py
```

或者 `python -m multiplan`。

1. 打开一个方案 JSON（例如 `schemes/2791全船方案6test.json`），填好 0 组参数，点"确定 0 组参数"。
   - 0.10：配置表 xlsx
   - 0.11：船壳 IGES
   - 0.14：舱室初始模型
   - 0.15：水舱 IGES
2. 点预处理，算出舱壁位置和台阶面，大约 50 秒。
3. 调整其余参数，点"生成 IGS"。
   - 货舱输出 `finalship.igs`。
   - 机舱在后台子进程里同时生成，输出在 `data/engine_room_runs/run_<时间>/`。
   - 两边互不影响，一边失败时另一边照常完成，状态栏分别报告。

参数页"7.机舱区域"的三个设置：

| 参数 | 默认 | 说明 |
|---|---|---|
| 7.1 机舱生成 | 是 | 填"否"跳过机舱 |
| 7.2 机舱程序目录 | 空 | 空表示自动找 `engine_room/` 下的机舱包 |
| 7.3 机舱模板case | 空 | 空表示用 `cases/engine_room_all_layers.json` |

### 只跑机舱

```bash
python -m multiplan.engine_room.bridge schemes/2791全船方案6test.json
```

整套大约 70 秒。只生成并校验 case，不跑几何：

```bash
python -m multiplan.engine_room.bridge schemes/2791全船方案6test.json --case-only --output /tmp/er_case
```

输出目录里有：

- `engine_room_case.json`：联动后的 case
- `engine_room.mapping.json`：哪些值从方案改成了什么
- `<case>_<时间>/`：`engine_room_overview.igs`、`deck_boundary_fr.igs` 和 `manifest.json`（状态和回读警告）

## 货舱与机舱怎么联动

机舱 case 以模板为底，只覆盖两边共用的项：

| 方案参数 | 机舱 case 中被覆盖的项 |
|---|---|
| `y_list` | 纵向强梁 Y，舱室 `Y_MAIN_*` 布筋规则 |
| `y_list` + `1.2_纵骨间距1_均分数量` | 甲板纵骨 Y：相邻纵桁之间等分，与货舱 `multiplan.cargo.layout.candidates.y_candidates` 的规则一致；舱室 `Y_ORDINARY_*` 规则 |
| `y_list` 末项（内壳） | 纵骨确认范围；内壳上的纵舱壁 Y |
| `y_list` 第 i 项 | 模板里位于第 i 道纵桁上的纵舱壁 |

肋位、甲板标高、梁拱、双层底、开孔、舱室都保留模板原值。机舱的这些标高和货舱本来就不同，用在 H2860 机舱船壳上也必须保持原值。

机舱用子进程运行，有两个原因：OCC 崩溃不会带走 GUI；机舱的 `engine_room`、`jicang` 包不会和货舱代码混在同一个进程里。

## 测试

单元测试和集成测试（集成测试缺 OCC 或 2791 模型时自动跳过）：

```bash
python -m unittest discover -s tests -t .
```

只跑单元测试：

```bash
python -m unittest discover -s tests/unit -t .
```

全流程回归：在临时目录用 H2873 局部船壳跑一遍货舱流程，生成每个产物的几何指纹（面数、包围盒、面积/质心哈希），和重构前的基线比对：

```bash
PYTHON=../.venv/bin/python tests/regression/regress.sh tests/regression/h2873_partial_scheme.json /tmp/snap.json tests/regression/baseline_h2873_partial.json
```

`data/shape_2.igs` 只有一段船壳，流程会停在内底（见"已知问题"），所以回归只覆盖到内底之前的 48 个产物。

机舱自带测试：

```bash
cd engine_room/engine_room_intranet_20261217_deck_fr_offline && python -m unittest discover -p 'test_*.py'
```

## 已知问题

- **缺完整船壳**：`data/shape_2.igs` 只是 H2873 船首一段（X 270000–360000），没有平行中体。用它跑货舱会停在内底。要跑到 `finalship.igs`，需要完整的 H2873 或 2791 船壳。
- **H2873 方案下的机舱**：H2873 的内壳在 Y=25550，超出了 H2860 机舱船壳的甲板范围，机舱会报"LONG-BULKHEAD-Y-25550 找不到对应的支撑甲板"。需要 H2873 的机舱船壳和对应模板。2791 方案可以正常跑完。
- **OCC 7.8 不兼容**：见上面"环境"一节。
