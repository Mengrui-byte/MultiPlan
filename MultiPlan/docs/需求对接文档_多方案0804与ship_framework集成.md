# 需求对接文档：多方案0804 与 ship_framework_symmetric_inputs_20260910_v5 集成方案

## 一、背景与目标

目前存在两个独立项目：
- **多方案0804**：提供GUI界面，用户通过参数表配置船型参数，生成多方案JSON配置，并调用建模流程生成最终IGS模型。
- **ship_framework_symmetric_inputs_20260910_v5**（以下简称 ship_framework）：输入为舱室OCX或IGS文件，输出为修改后的IGS和OCX。核心功能是根据参数对舱室IGS做精细化处理（如布筋、提取水密面等）。

**目标**：将ship_framework的功能接入多方案0804，实现参数自动同步与文件流转自动化，消除当前"手动修改、手动替换文件"的断点。

---

## 二、需要对接的两大功能点

### 🔗 对接点1：GUI参数修改 → 自动同步到 ship_framework 的坐标参数

#### 当前现状（有问题）
- 用户在GUI中修改参数（如 四平台高度、第一个纵桁、双层底高度、双壳宽度 等）
- 这些参数影响船体结构的关键坐标值
- **但目前 ship_framework 内部使用的是硬编码的固定坐标值**，不会随GUI变化而自动更新
- 用户只能手动去修改 ship_framework 代码中的参数

#### 需求描述
当用户在GUI界面中修改了与**舱室结构**相关的参数后，ship_framework 内部对应的坐标值应自动同步变化。

#### 具体参数映射关系

| GUI参数名称（多方案0804） | GUI默认值 | ship_framework中对应的含义 | ship_framework中对应的坐标变化 |
|---|---|---|---|
| **0.6_4平台高度** | 5195 | Z方向舱室纵向筋布筋位置之一 | z_list中的`pf4`项从5195变为新的值 |
| **0.8_第一个纵桁** | 2730 | Y方向第一个纵桁的Y坐标 | y_list中的第一项从2730变为新的值 |
| **0.5_双层底高度** | 2380 | 内底高度坐标 | z_list中的`z_start`从2380变为新的值 |
| **0.7_双壳宽度** | 2400 | 内壳距中线面的距离 | y_list末项坐标变化（如2400改为2450则末项从23100改为23050） |
| **0.9_纵桁间距** | 2520 | Y方向纵桁间隔 | 影响y_list中间位置的坐标值 |
| **0.3_主甲板高度** | 30200 | 主甲板Z坐标 | z_max坐标值变化 |
| **0.2_舱口围甲板高度** | 32150 | 舱口围顶部Z坐标 | z_max坐标值变化 |

#### 参数流向说明

```
GUI参数变化 (如 四平台高度 5195→5295)
    │
    ▼
多方案0804 generate_stepinfo 阶段 (generate_stepinfov2/generate_stepinfo.py)
    │  参数 params = { 'z_second': 5195, ... }
    │  生成 steps_result.json (内含 y_list, z_list, x_list)
    ▼
GenerateIgsWorker.run() 读取 steps_result.json
    │  get_z_candidates() → z_stiff_list (筋位坐标列表)
    │  get_y_candidates() → y_panel_list, y_stiff_list (面板/筋位坐标列表)
    │  其中 y_stiff_list 已经体现了GUI修改后的坐标 (如 [2730, 7770, 12810, 17850, 23100])
    ▼
目前传参路径:
  generation.py 中通过函数参数传入各模块:
    - generate_y()          → 参数 y_start, y_step, z_second 等
    - generate_innerY()     → 参数 pf4_z 等
    - run_pipelineZ()       → 参数 y_stiff_list 等
    - run_pipelineX()       → 参数 z_stiff_list 等
    - run_pipelineZmaindeck() → 参数 主甲板高度, 双壳宽度 等
    - run_pipelineZinner()  → 参数 z_panel_list 等

  ★ ship_framework 内部 (fine727.py, fine.py 等) 的硬编码坐标已被注释:
    # value_list=[2300.0, 5195.0, 8090.0, 10985.0, 13880.0, 16775.0,
    #            19670.0, 22565.0, 25460.0, 28355.0]

    refine_z_face() 已通过 y_stiff_list 参数接收外部传入的纵筋坐标
```

#### 需要实现的功能

1. **确认所有从GUI到ship_framework内部函数的参数传递路径是完整的**，即：所有在ship_framework内部曾硬编码的坐标值，现在都已改为通过函数参数由外部传入。

2. **检查并补全以下潜在遗漏点**：
   - `fine727.py` 第854-893行注释掉的内容，确认是否都需要外部参数替代
   - `fine.py` 中类似的硬编码
   - `inner_bottom/fine_inner.py` 中的硬编码
   - `hatch_coaming/finehatch.py` 中的硬编码

3. **确保参数传递链路完整**：
   ```
   GUI修改 → JSON保存 → steps_result.json生成 → y_list/z_list/stiff_list → 
   各pipeline函数 → ship_framework refine函数
   ```

---

### 🔗 对接点2：舱室IGS文件自动替换（预设方案IGS → 新方案IGS）

#### 当前现状（有问题）
- 多方案0804在生成新方案后，会调用 refine_z_63 等模块生成最终的IGS模型
- 其中 `extract_non_watertight_facesv5.py` 的 `prepare_extraction_context()` 函数需要输入两个IGS：
  - `reference`：舱室初始版IGS（如 `WBT2.igs`）
  - `comparison`：船壳IGS（即GUI输入的船壳文件）

- **目前是硬编码路径**：
```python
# fine727.py 中
context = prepare_extraction_context(
    reference=r"C:\Users\wangxiaoxuan\Desktop\0719\code\refine_z_63\WBT2.igs",
    comparison=r"C:\Users\wangxiaoxuan\Desktop\0719\code\data\shape_2.igs"
)
```

- 当GUI参数变化后，需要将**新生成的舱室IGS**作为 reference 输入
- 目前用户需要手动找到新生成的舱室IGS文件，再手动替换这个路径

#### 需求描述
多方案0804在生成新方案的过程中已经产出了新的舱室IGS，**该新IGS应自动作为 `prepare_extraction_context()` 的 reference 参数**，取代默认的 `WBT2.igs`。

#### 文件流转关系

```
多方案0804 建模流程:
  generate_stepinfo (参数计算)
    → generate_y() 生成 Y方向面 → y_faces_refined.igs
    → generate_innerY() 生成内舱壁 → hfinal_faces_refined.igs, refined_hengcangbi_1.igs
    → run_pipelineZ() 生成Z方向面 → 5_refined_z_faces.igs, 6_finez.igs
    → run_pipelineZmaindeck() 生成主甲板 → 7_refined_maindeck.igs
    → run_pipelineZinner() 生成内底板 → 6_finez_test.igs (内底面细分)
    → run_pipelineX() 生成X方向面 → 5_x_fr_bottom.igs, 6_x_fr_top.igs, quad_sections.igs

  合并后的 finalship.igs → 这就是新方案的舱室IGS

ship_framework 目前手动模式:
  prepare_extraction_context(
    reference="WBT2.igs",        ← 应该是新方案的舱室IGS
    comparison="shape_2.igs"     ← 船壳文件 (已通过GUI的0.11参数传入)
  )
```

#### 需要实现的功能

1. **将生成的舱室IGS路径传递给 ship_framework**：
   - 在多方案0804生成 `finalship.igs`（或其他指定的舱室IGS）后
   - 将路径作为参数传递给 `refine_z_face()` → `generate_edges_from_igs()` → `prepare_extraction_context()`

2. **修改函数签名与调用链**：
```
当前调用链:
  generation.py → run_pipelineZ() → make_z_face_pipeline727.run_pipeline()
    → refine_z_face(input_igs, output_igs, ...)
      → generate_edges_from_igs(...)
        → extract_non_watertight_facesv5.py
          → prepare_extraction_context(
              reference="硬编码路径",     ← 改为参数传入
              comparison="硬编码路径"      ← 改为参数传入
            )

目标调用链:
  generation.py
    → json_data['舱室IGS路径'] = new_cabin_igs_path  ← 新增字段
    → run_pipelineZ(..., cabin_igs_path)            ← 增加参数
      → refine_z_face(...)
        → generate_edges_from_igs(..., cabin_igs_path)
          → prepare_extraction_context(
              reference=cabin_igs_path,    ← 接收外部参数
              comparison=ship_hull_igs_path ← 接收外部参数
            )
```

3. **需要修改的文件清单**：
   - `generation.py`：在生成 `finalship.igs` 后，将路径传入 pipeline
   - `refine_z_63/make_z_face_pipeline727.py`：增加 `cabin_igs` 参数
   - `refine_z_63/fine727.py`：`refine_z_face()` 增加参数，传入到 `generate_edges_from_igs()`
   - `refine_z_63/extract_non_watertight_facesv5.py`：`prepare_extraction_context()` 的 reference 和 comparison 改为由调用方传入

---

## 三、数据流全景图

```
┌─────────────────────────────────────────────────────────────┐
│                   多方案0804 (GUI界面)                      │
│                                                             │
│  用户修改参数 (四平台高度、第一个纵桁、双壳宽度...)           │
│      │                                                      │
│      ▼                                                      │
│  JSON配置生成 (如5舱方案3.json)                             │
│      │ 包含所有舱室相关参数                                 │
│      ▼                                                      │
│  generate_stepinfo()                                        │
│      输入: GUI参数JSON                                      │
│      输出: steps_result.json (含 y_list, z_list, x_list)    │
│      │                                                      │
│      ▼                                                      │
│  GenerateIgsWorker.run()                                    │
│      │                                                      │
│      ├─ get_y/z/x_candidates() ─→ y_panel_list, y_stiff_list│
│      │                            z_panel_list, z_stiff_list│
│      │                            bottom_xlist, top_xlist   │
│      │                                                     │
│      ├─ generate_y()    ──→ y_faces_refined.igs            │
│      ├─ generate_innerY() ──→ hfinal_faces_refined.igs     │
│      ├─ run_pipelineZ()  ──→ 5_refined_z_faces.igs        │
│      │                       ocx_with_Z_with_stiffenerd.3docx│
│      ├─ run_pipelineZmaindeck() → 7_refined_maindeck.igs   │
│      ├─ run_pipelineZhatch() → hatch_coaming_y.igs         │
│      ├─ run_pipelineZinner() → 6_finez_test.igs            │
│      ├─ run_pipelineX()  ──→ 5_x_fr_bottom.igs            │
│      │                       6_x_fr_top.igs                │
│      │                       quad_sections.igs             │
│      │                                                     │
│      └─ merge → finalship.igs (新方案舱室IGS)               │
│                                                             │
└──────────────────────┬──────────────────────────────────────┘
                       │
                       │  ★ 对接点2: 新舱室IGS + 船壳IGS传入
                       ▼
┌─────────────────────────────────────────────────────────────┐
│              ship_framework_symmetric_inputs_20260910_v5    │
│                                                             │
│  refine_z_face()                                            │
│      │                                                     │
│      │  ★ 对接点1: y_stiff_list, x_list, y_list 参数传入    │
│      │    (内含GUI修改后的坐标值)                           │
│      │                                                     │
│      ├─ generate_edges_from_igs()                          │
│      │     │                                                │
│      │     └─ extract_non_watertight_facesv5.py             │
│      │           prepare_extraction_context(                │
│      │             reference=新方案舱室IGS,  ← 对接点2      │
│      │             comparison=船壳IGS         ← 对接点2     │
│      │           )                                          │
│      │           → 提取水密边缘、投影到OCX面板               │
│      │                                                     │
│      └─ 更新OCX → 输出 ocx_with_Z_with_stiffenerd.3docx    │
│                                                             │
└─────────────────────────────────────────────────────────────┘
```

---

## 四、需要修改的文件清单

### 对接点1：参数自动同步

| 文件 | 修改内容 |
|---|---|
| `parameter_gui_app/generation.py` | 确认所有从JSON到pipeline的传参完整（目前大部分已实现） |
| `refine_z_63/fine727.py` | 检查注释掉的硬编码坐标（854-893行），确认均已改为参数传入 |
| `refine_z_63/fine.py` | 检查硬编码坐标是否已改为参数传入 |
| `refine_z_63/inner_bottom/fine_inner.py` | 检查硬编码坐标是否已改为参数传入 |
| `refine_z_63/hatch_coaming/finehatch.py` | 检查硬编码坐标是否已改为参数传入 |

### 对接点2：舱室IGS自动替换

| 文件 | 修改内容 |
|---|---|
| `parameter_gui_app/generation.py` | 在 `GenerateIgsWorker.run()` 中：1) 合并生成 finalship.igs 后，保留路径变量；2) 将 `finalship.igs` 路径和船壳IGS路径作为参数传入下游 |
| `refine_z_63/make_z_face_pipeline727.py` | `run_pipeline()` 增加参数 `cabin_igs` 和 `hull_igs`，传递给 `refine_z_face()` |
| `refine_z_63/fine727.py` | `refine_z_face()` 增加参数 `cabin_igs` 和 `hull_igs`，传递给 `generate_edges_from_igs()` |
| `refine_z_63/extract_non_watertight_facesv5.py` | `prepare_extraction_context()` 去掉硬编码默认值 `DEFAULT_REFERENCE` 和 `DEFAULT_SHAPE`，改为必须由调用方传入 |

### 对接点2 补充说明

- **船壳IGS路径**：用户已在GUI中通过 `0.11_船壳文件位置` 参数指定（默认为 `shape_2.igs`），该参数已在 `generation.py` 中通过 `json_data['0.11_船壳文件位置']` 获取并传递给 `run_pipelineZ()` 的 `shape` 参数（第377行），需要进一步透传到 ship_framework。
- **舱室IGS路径**：新生成的 `finalship.igs` 是当前建模流程的最终产物，其路径需要在生成后传递给 ship_framework。

---

## 五、优先级建议

| 优先级 | 功能 | 原因 |
|---|---|---|
| P0 | 舱室IGS自动替换（对接点2） | 目前是完全手动，影响整个流程的自动化 |
| P1 | 参数同步确认与补全（对接点1） | 大部分参数传递已实现，需要检查确认是否有遗漏 |

---

## 六、注意事项

1. **路径管理**：
   - 当前硬编码路径中包含 `C:\Users\wangxiaoxuan\Desktop\0719\code\...`，应改为相对路径或配置文件管理
   - 建议所有IGS路径统一从JSON配置中读取，或使用 `data/` 目录的相对路径

2. **OCX输出**：
   - ship_framework除了输出IGS外，还输出OCX文件（`.3docx`格式）
   - OCX文件同样需要确保路径管理与igS一致

3. **兼容性**：
   - 修改后需确保"默认方案"（不修改任何参数的情况）的运行结果与当前保持一致
   - 建议保留一个"默认舱室IGS"作为回退方案（当新IGS生成失败时使用）

4. **测试建议**：
   - 选择1-2个典型方案（如5舱方案3）进行端到端测试
   - 验证点：修改一个参数（如四平台高度5195→5295），确认finalship.igs中的对应坐标已变化，且ship_framework能正常读取处理