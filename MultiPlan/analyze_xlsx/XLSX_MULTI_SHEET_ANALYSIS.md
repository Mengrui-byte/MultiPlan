# 2791 配置表多 Sheet 静态分析

## 结论

当前 `read_xlsx` 的读取代码不需要因为 `2791配置表_20260714.xlsx` 新增 Sheet 而立即修改。原因是：

- `read_xlsx.py` 中的三次 `pandas.read_excel` 都没有传入 `sheet_name`。
- 当前安装的 pandas 默认 `sheet_name=0`，因此三次读取都只读取第一个 Sheet。
- 新工作簿的第一个 Sheet 仍是 `货舱区主船体`，行列尺寸为 81 行、14 列，代码使用的 A:D、H、K、N 列布局保持兼容。
- 新增的 `主尺度信息`、`甲板舱口围输入`、`阈值` 三个 Sheet 不会被现有 `read_xlsx` 自动读取。

本次只做静态分析，没有修改 Python 代码，也没有运行项目或模拟 GUI。

## 工作簿结构对比

| 文件 | Sheet 顺序 |
| --- | --- |
| `配置表_20260323.xlsx` | `货舱区主船体` |
| `配置表_20260528.xlsx` | `货舱区主船体`、空的 `Sheet1` |
| `2791配置表_20260714.xlsx` | `货舱区主船体`、`主尺度信息`、`甲板舱口围输入`、`阈值` |

### 第一个 Sheet 的兼容性

现有代码的读取位置如下：

| 代码位置 | 读取内容 | 读取方式 |
| --- | --- | --- |
| `read_xlsx.py:12` | A:D，底部强框/舱壁分段 | `usecols=[0, 1, 2, 3]` |
| `read_xlsx.py:73` | H 列，顶部强框 FR 编号 | `usecols=[7]`、`skiprows=4` |
| `read_xlsx.py:142-147` | K、N 列，Y/Z 坐标 | `usecols=[10, 13]`、`skiprows=3` |

对比新旧第一个 Sheet 后，代码实际使用的数值、FR 编号和列位置没有变化。已观察到的差异及影响如下：

- 相对 `配置表_20260323.xlsx`，A 列的部分类型由 `舱壁` 改为 `水密舱壁`。`read_xlsx.py:192` 和 `xlsx_utils.py:17` 已同时接受这两个字符串，不需要修改。
- 相对 `配置表_20260528.xlsx`，H27:H30 的单位文本 `m` 被删除。这些单元格不是 `FR数字`，现有正则会跳过它们，不影响顶部强框解析。
- 旧文件中 F/G 区域的主尺度说明、J20/J21 的说明文本不属于现有读取列，因此删除不会影响当前逻辑。

### 仍需注意的结构假设

虽然当前文件兼容，代码依赖“`货舱区主船体` 永远是第一个 Sheet”。如果以后有人调整 Sheet 顺序，现有代码会静默读取错误的表。未来维护时建议显式指定：

```python
pd.read_excel(file_path, sheet_name="货舱区主船体", ...)
```

这属于后续加固建议，不是本次文件变更的必需修改。

## 新增 Sheet 内容

### `主尺度信息`

表头为 `名称`、`数值(m)`、`备注`。目前包含 `LPP`、`RuleLength`、`BlockCoefficient`、`FP_Pos`、`MouldedBreadth`、`MouldedDepth`、`ScantlingDraught`、`DesignSpeed`、`AP_POS` 等名称。

其中部分值为空（例如 `FP_Pos`、`DesignSpeed`、`AP_POS`）。另外，`BlockCoefficient` 是方形系数，并不应按米处理；调用方应按参数语义而不是只按表头单位转换。

### `甲板舱口围输入`

主要参数在 A:B 两列：

`B`、`D`、`Camber Z`、`Camber Y`、`W`、`T`、`F.E.`、`Xstart`、`Xend`、`Hatch Y`、`E`、`St Y`。

主值位于 B 列，单位表头为 mm。Xstart/Xend 行还在 D 列保留了另一组数值；如果业务需要这组数值，不能只读取 A:B，应明确读取 D 列及其含义。

### `阈值`

表头为 `名称`、`数值(mm)`、`来源`，包含：

- `阈值1`：1000
- `阈值2`：1000
- `阈值3`：900

## 后续调用方式

当前 GUI 的 `0.10_舱壁位置` 参数仍决定传给 `read_xlsx` 的工作簿路径。若要读取这份新文件，应先在 GUI 中把该参数改为新文件路径；相对路径按程序当前工作目录解析，例如从 `code` 目录启动时可使用：

```text
data\2791配置表_20260714.xlsx
```

### 按名称读取单个参数

建议按 Sheet 名和参数名读取，不要依赖 Sheet 序号或固定单元格行号。下面是后续接入时可复用的示例（仅说明调用方式，本次未加入项目）：

```python
import pandas as pd


def read_named_value(file_path, sheet_name, parameter_name):
    table = pd.read_excel(file_path, sheet_name=sheet_name, usecols=[0, 1])
    table.columns = ["name", "value"]
    matched = table.loc[
        table["name"].astype(str).str.strip() == parameter_name,
        "value",
    ]
    if len(matched) != 1:
        raise KeyError(f"{sheet_name} 中找不到唯一参数: {parameter_name}")
    return matched.iloc[0]


file_path = self.data["0.10_舱壁位置"]
lpp = read_named_value(file_path, "主尺度信息", "LPP")
hatch_width = read_named_value(file_path, "甲板舱口围输入", "W")
threshold_1 = read_named_value(file_path, "阈值", "阈值1")
```

如果需要一次性读取整个 Sheet，可以使用：

```python
all_sheets = pd.read_excel(file_path, sheet_name=None)
threshold_table = all_sheets["阈值"]
```

在现有 GUI 工作线程中，工作簿路径对应 `self.data["0.10_舱壁位置"]`；如果在 `read_xlsx(file_name)` 内部接入，则对应 `os.fspath(file_name)`。新增 Sheet 参数尚未进入任何原有生成流程，后续应在明确消费方后再传入具体函数。

## 静态检查范围

- 检查了 `read_xlsx`、`xlsx_utils` 及项目内其他 `read_excel` 调用点。
- 只读解析了三个旧/新工作簿的 Sheet 元数据、第一 Sheet 关键列和新增 Sheet 参数布局。
- 未修改项目 Python 文件、未导入项目模块、未执行项目代码。
