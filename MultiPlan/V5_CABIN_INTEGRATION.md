# v5 舱室模块合并与 cabin 生成流程说明

更新日期：2026-11-02  
合并基础：`ship_framework_symmetric_inputs_20260910_v5.zip`

## 1. 本次合并范围

本次没有整包覆盖旧框架，只合并 v5 中与舱室参数化相关的核心模块，并保留原有船体结构生成流程。

新增/替换的核心文件：

```text
cargo_hold_service.py
parametric_cargo_hold.py
iges_import.py
test_cargo_hold_service.py
test_iges_import.py
validation/symmetric_inputs_20260910.json
```

保留并接入主流程的文件：

```text
parameter_gui_app/generation.py
parameter_gui_app/hull_params.py
parameter_gui_app/param_defs.py
parameter_gui_app/param_defs728.py
```

## 2. v5 相对 v4 的能力变化

1. 支持 IGES 舱室输入。
   - OCX 输入：`.3docx`、`.ocx`、`.xml`
   - IGES 输入：`.igs`、`.iges`
   - IGES 输入通过 `iges_import.py` 重建舱室几何子集。

2. Y 方向正负自动同步。
   - 修改 `+Y` 时自动同步 `-Y`。
   - 修改 `-Y` 时自动同步 `+Y`。
   - 两侧目标冲突会拒绝生成。

3. `inspect_model()` 新增：
   ```python
   ModelParameters.source_format
   ModelParameters.import_report
   ```

4. 服务层新增：
   ```python
   synchronize_targets()
   ```

5. `generate_model()` 支持从 IGES 输入生成 IGES + OCX，但生成的 OCX 只包含可重建的舱室几何，不恢复原始设计元数据。

## 3. 新增输入参数

在参数定义中新增：

```text
0.14 舱室初始模型
```

对应 JSON key：

```text
0.14_舱室初始模型
```

该参数是舱室联动流程的必需输入，值应为原始舱室模型：

```text
*.3docx
*.ocx
*.xml
*.igs
*.iges
```

## 4. 当前生成流程

启用舱室联动后，主生成流程为：

```text
1. 读取方案参数
2. 读取当前方案 UI 参数和派生的 Y 平面列表
3. 读取 0.14 舱室初始模型并识别 Y/Z 源平面
4. 按默认方案基准坐标自动识别 0.14 中与各参数对应的平面（0.7_双壳宽度按“半船宽 − 双壳宽度”识别内壳面），再把当前方案目标提交给 v5
5. 无需打开 v5 界面即可继续生成；打开 v5 界面时会显示自动匹配结果，仅在主动逐平面编辑后，手工目标才按平面 key 覆盖自动目标
6. `validate_targets()` / `generate_model()` 统一使用 v5 服务；不合法的最终组合明确报错，参数变化但找不到对应平面也明确报错
7. 生成：
   - cabin.igs
   - cabin.3docx / cabin.ocx
   - cabin.parameters.json
   - cabin.report.json
   - cabin.mapping.json（自动匹配与手工覆盖记录）
7. 生成 Y 结构和内舱壁
8. 合并：
   - data/y_faces_refined.igs
   - data/newneicangbi.igs
   - cabin.igs
9. 输出：
   - data/structure_with_cabin.igs
```

## 5. 输出位置

每次舱室生成使用独立目录：

```text
data/cabin_runs/cabin_xxxxxxxx/
```

输出：

```text
data/cabin_runs/cabin_xxxxxxxx/cabin.igs
data/cabin_runs/cabin_xxxxxxxx/cabin.3docx
data/cabin_runs/cabin_xxxxxxxx/cabin.parameters.json
data/cabin_runs/cabin_xxxxxxxx/cabin.report.json
data/cabin_runs/cabin_xxxxxxxx/cabin.mapping.json
```

合并后的结构输出：

```text
data/structure_with_cabin.igs
```

## 6. 主流程修改位置

修改在：

```text
parameter_gui_app/generation.py
```

关键位置：

1. 导入 v5 服务：

```python
from cargo_hold_service import inspect_model, generate_model, validate_targets
```

2. 生成舱室模型：

```python
cabin_igs = self._generate_cabin(json_data)
```

3. 生成 Y 结构和内舱壁后合并：

```python
merge_iges_files(
    [
        os.path.join('data', 'y_faces_refined.igs'),
        os.path.join('data', 'newneicangbi.igs'),
        str(cabin_igs),
    ],
    os.path.join('data', 'structure_with_cabin.igs'),
)
```

4. `_generate_cabin()` 负责：
   - 解析 `0.14_舱室初始模型`；
   - 支持绝对路径、JSON 同目录相对路径、项目根目录相对路径；
   - 调用 `inspect_model()`；
   - 使用既有方案目标，并叠加 v5 平面编辑器显式修改的目标；
   - 调用 `generate_model()`；
   - 返回 `cabin.igs` 路径。

## 7. Y/Z 目标映射规则

自动联动不再按“可编辑平面排序”硬套方案层位。`build_gui_cabin_targets()` 以**默认方案的坐标基准**识别 0.14 中的对应平面：

| GUI 参数 | 默认方案基准 | 说明 |
| --- | --- | --- |
| `0.5_双层底高度` | `Z=2380` | 内底坐标面 |
| `0.6_4平台高度` | `Z=5195` | 4 平台坐标面 |
| `0.7_双壳宽度` | `Y = 半船宽 − 2400` | 内壳面，不是直接坐标；见下文 |
| `3.2_3平台高度` | `Z=13880` | 原始模型中常为参考平面 |
| `3.1_2平台高度` | `Z=22565` | 2 平台坐标面 |
| `y_list` | `Y=2730 … 23100` | 纵桁/内壳平面；末项必须与双壳宽度公式一致 |

### 0.7 双壳宽度的特殊处理

`0.7_双壳宽度` 不是直接坐标。内壳面 Y 坐标按下面的公式识别和生成：

```text
源内壳面 Y   = 半船宽 − 原始双壳宽度
目标内壳面 Y = 半船宽 − 当前双壳宽度
```

半船宽从配置表 `0.10_舱壁位置` 读取：
「主尺度信息」的 `MouldedBreadth`（m）和「甲板舱口围输入」的 `B`（mm）
都会读取；两者不一致时，取与当前方案 `data/stepinfo/steps_result.json`
的 `max_y` 最接近的值。配置缺失时直接回退到 `max_y`。

例如船宽 56000 mm：

```text
半船宽 = 28000
原始双壳宽度 2400 → 源内壳面 28000 − 2400 = 25600
当前双壳宽度 2450 → 目标内壳面 28000 − 2450 = 25550
提交给 v5：{"from": 25600, "to": 25550}
```

因此即使默认基准的 `y_list` 末项是 23100（船宽 51000 的模型），
换到船宽 56000 的原始舱室时也会按 25600 → 25550 正确绑定内壳面。
默认基准之外的规则 Y 层（如 22890 = 2730 + 8 × 2520）也会按
`0.8_第一个纵桁 + n × 0.9_纵桁间距` 自动识别。

匹配顺序：

```text
1. 基准坐标精确相等的平面（2380 只对应 2380，不会对应 22565）；
2. 同一层附近的最近平面（默认相邻层间距的 10%，兼容原始模型内底 2300、
   纵桁 2930 等历史坐标）；
3. Y 方向在源平面数与方案层数相同时，按顺序兜底；
4. 仍找不到：变化参数明确报错，不静默生成“参数已改、舱室没变”的模型。
```

精确匹配是本次修复的核心。真实原始舱室中 `Z=13880`、`Y=7770…17850` 往往只有参考平面，没有舱室坐标面；`Z=23530` 等又是另一个可编辑面。旧实现把所有可编辑平面按顺序排列，会把 2 平台 `22565` 错配到 3 平台 `13880`，默认方案因为值不变而“看起来正常”，一改参数就出现跨层或几何错误。现在按基准坐标定位后，只移动真正对应的平面。

参考平面没有舱室坐标面，手工 v5 界面仍保持只读；但自动联动允许只更新其参考坐标（`auto_movable`），因此 `3.2_3平台高度` 随 4 平台变化时不会阻断生成，也不会改变舱室几何。纯参考平面若缺少对称面，只提示、不阻断。

默认基准适用于 `5舱默认方案1.json` 对应的原始舱室。换用其它原始模型时，可在方案 JSON 中增加：

```json
"0.14_舱室基准参数": {
  "0.5_双层底高度": 2300,
  "0.6_4平台高度": 5195,
  "0.7_双壳宽度": 2400,
  "0.8_第一个纵桁": 2730,
  "0.9_纵桁间距": 2520,
  "3.2_3平台高度": 13880,
  "3.1_2平台高度": 22565,
  "z_list": [2300, 5195, 8090, 10985, 13880, 16775, 19670, 22565, 25460, 28355],
  "y_list": [0, 2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 23100]
}
```

未提供时使用内置默认基准；原始模型坐标与默认值相差不超过相邻层间距 10% 时会自动就近识别。

手工目标仍以 v5 的平面 key（例如 `z:2300.000000`）标识，并覆盖自动目标。平面编辑器确认前对“自动 + 手工”组合校验，整船生成时再由 v5 引擎校验一次；冲突会明确报错，不静默跳过用户指定的值。

“舱室平面参数（v5）”对话框现在会在打开时直接显示按当前方案自动匹配的目标（蓝色），用户只需在需要时手工覆盖。编辑结果按手工目标保存；不编辑也能自动生成。更换 0.14 文件或载入另一份参数 JSON 时，旧手工目标会清空。生成前检查源文件路径和 SHA-256；若源文件变化，清空旧手工目标并继续按当前方案自动生成。

例如 0.14 原始舱室含 `Z=2380` 平面，当前方案的 `0.5_双层底高度` 为 `2300`，自动联动会向 v5 提交 `{"from": 2380, "to": 2300}`；`0.6`、`3.2`、`3.1` 同理；`0.7_双壳宽度` 则按“半船宽 − 双壳宽度”提交内壳面，例如 56000 船宽时 `{"from": 25600, "to": 25550}`。不需要在 v5 编辑器中重复输入；随后舱室生成结果继续参与各方向结构合并。每次生成还会写出 `cabin.mapping.json`，记录源文件哈希、方案参数、v5 参数和逐平面映射日志，便于核对。

v5 对话框也保留独立生成入口：选择 IGES 输出位置后点击“单独生成 IGES + OCX”，后台调用同一 `generate_model()` 服务，并使用自动 + 手工目标。点击“应用到整船生成”则只保存本次显式修改的目标，整船流程继续生成既有 Y/Z/X 结构并合并舱室。

## 8. 已知边界

1. `cabin.igs` 目前已合并到 `structure_with_cabin.igs`。
2. 后续 X/Z 细化流程仍读取各自的旧中间文件；如果需要让它们直接基于含舱室模型，需要继续改这些下游接口。
3. IGES 输入生成的 OCX 是舱室几何子集，不恢复原始船名、编号、材料、用途、参考平面等元数据。
4. 真实 IGES 几何导入/导出需要 `OCC`（pythonocc-core）。本机可用 FreeCAD 自带 Python 运行几何测试；GUI 运行仍需 PyQt5 与完整项目依赖。
5. 自动匹配默认只认“默认方案基准坐标 + 相邻层就近”。若换用的原始舱室与默认方案差异很大，应通过 `0.14_舱室基准参数` 明确基准，避免就近匹配产生歧义。

## 9. 建议验证命令

在安装 OCC 的环境中运行：

```sh
python -m unittest -v \
  test_ocx_to_iges.py \
  test_move_iges_z.py \
  test_parametric_cargo_hold.py \
  test_ocx_export.py \
  test_cargo_hold_service.py \
  test_iges_import.py
```

GUI 环境可额外运行：

```sh
python test_cargo_hold_gui.py
```

## 10. 2791 新舱室（8 舱室）接入

`data/2791/2791merge.3docx` 已作为新的 0.14 候选模型接入，配套方案为
`2791新舱室方案.json`，基准坐标见 `0.14_舱室基准参数`。该模型可正常读取
8 个舱室、202 个边界面和新的 Z/Y 坐标层，自动联动目标已验证。

当前阻断项：`NO5货舱` 的边界面 `nplcid588` 边界曲线首尾相差 23296.7 mm，
未闭合。按“不修改几何”的要求，生成入口会停止并报告舱室、面编号和间距，
不做补洞或改点。需在原始 CAD 中补齐该边界后重新导出 `.3docx`。

详见 `2791新舱室_0.14接入说明.md` 与 `data/2791/2791_舱室诊断报告.md`。
