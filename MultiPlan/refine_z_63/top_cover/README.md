# Z 方向顶部水密盖板（Top Cover）

接在 X 方向 `run_pipelineX` 之后运行，输入直接来自 X 方向横舱壁成果，不需要额外参数。

## 输入

| 输入 | 作用 |
| --- | --- |
| `data/ocx_with_X.3docx` | 只读；取 `tightness=WaterTight` 的水密横舱壁 X 坐标，用最小值/最大值作为盖板 X 边界 |
| `data/hengcangbi.igs` | 横舱壁几何；在 X 边界范围内取包围盒，Y 取左右对称最大半宽，Z 取最高点 |
| `data/tmp.3docx` | 初始空 OCX 模板；读取后新建独立 OCX，不修改模板本身 |

## 输出

| 输出 | 内容 |
| --- | --- |
| `data/z_top_cover.igs` | 盖板矩形曲面（IGES，单位 mm） |
| `data/z_top_cover.3docx` | 仅含这一块 Z 方向盖板的独立 OCX；不会追加到 X 方向 OCX |

OCX Panel 写法与现有 Z 方向板（`inner_bottom`、`maindeck`）一致：

- Panel 名称：`Z` + 板高（mm），例如 `Z21800`；
- `UnboundedGeometry/GridRef` 绑定 Z 参考面；
- `LimitedBy/GridRef` 绑定 Xmin、Xmax、Ymin、Ymax 参考面；
- `LimitedBy/FreeEdgeCurve3D` 写出矩形四周边界，每条 `Line3D` 带对应边界参考面的 `refid`。

## 调用

在 `parameter_gui_app/generation.py` 的 `run_pipelineX(...)` 之后：

```python
top_cover = run_pipelineZtopcover(
    'data',
    hengcangbi_iges_path=os.path.join('data', 'hengcangbi.igs'),
    ocx_in_path=os.path.join('data', 'ocx_with_X.3docx'),
    ocx_base_path=os.path.join('data', 'tmp.3docx'),
    output_iges_path=os.path.join('data', 'z_top_cover.igs'),
    output_ocx_path=os.path.join('data', 'z_top_cover.3docx'),
)
```

也可独立运行：

```bash
python -m refine_z_63.top_cover.make_top_cover_pipeline --data-root data
```

可选覆盖参数：`--x-min`、`--x-max`、`--z`、`--y-half`（单位均为 mm），
以及 `--ocx-base`、`--out-ocx`、`--panel-name`。
