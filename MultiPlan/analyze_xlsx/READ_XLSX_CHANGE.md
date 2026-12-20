# read_xlsx GUI 文件路径修改说明

## 修改目标

`read_xlsx` 不再固定读取 `data\配置表_20260528.xlsx`，改为读取程序运行时 GUI 界面中“0.10 舱壁位置”输入的文件路径。

## 数据传递关系

1. GUI 将“0.10 舱壁位置”的输入值保存到 `0.10_舱壁位置`。
2. `PreprocessWorker` 调用 `read_xlsx(self.data['0.10_舱壁位置'])`，将该值传入 `file_name`。
3. `read_xlsx` 通过 `os.fspath(file_name)` 得到实际读取路径。
4. 函数内三处 `pandas.read_excel` 均继续使用统一的 `file_path`，因此都会读取 GUI 指定的同一个 Excel 文件。

## 修改范围

- 仅修改 `code/analyze_xlsx/read_xlsx.py` 中输入 Excel 路径的赋值逻辑。
- 未修改 GUI、调用方、Excel 解析流程和 JSON 输出路径。
- 相对路径仍按程序运行时的当前工作目录解析，绝对路径可直接使用。

## 静态检查

- 已确认 `read_xlsx` 的唯一调用方会传入 GUI 参数 `0.10_舱壁位置`。
- 仅进行源码和 Python 语法静态检查，未运行项目或模拟 GUI。
