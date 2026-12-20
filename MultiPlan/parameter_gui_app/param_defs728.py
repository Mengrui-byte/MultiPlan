from typing import Any, Dict, List, Optional

from .models import ParamDef
from .value_utils import parse_scalar, value_to_text


def make_param(
    group: str,
    serial: str,
    name: str,
    symbol: str,
    default: Any,
    requirement: str,
    remark: str = "",
    split: bool = False,
    split_count: Any = "",
    split_values: Optional[List[Any]] = None,
) -> ParamDef:
    return ParamDef(
        group=group,
        serial=serial,
        name=name,
        symbol=symbol,
        default=value_to_text(default),
        requirement=requirement,
        remark=remark,
        split=split,
        split_count=value_to_text(split_count),
        split_values=None,
    )


PARAM_DEFS: List[ParamDef] = [
    make_param("货舱区全局", "0.1", "集装箱布置", "/", "高箱", "外部输入", "高箱方案/标箱方案 IGS"),
    make_param("货舱区全局", "0.2", "舱口围甲板高度", "D1", 32150, "外部输入", "主尺度"),
    make_param("货舱区全局", "0.3", "主甲板高度", "D", 30200, "结合梁拱", "主尺度"),
    make_param("货舱区全局", "0.4", "梁拱", "C", "Y21600+200", "外部输入", "主尺度"),
    make_param("货舱区全局", "0.5", "双层底高度", "Hd", 2380, "2000-2500，间隔步长50", "结构布置"),
    make_param("货舱区全局", "0.6", "4平台高度", "H4", 5195, "外部输入", "结构布置"),
    make_param("货舱区全局", "0.7", "双壳宽度", "W", 2400, "2200-2500，间隔步长50", "结构布置"),
    make_param("货舱区全局", "0.8", "第一个纵桁", "/", 2730, "外部输入", "结构布置"),
    make_param("货舱区全局", "0.9", "纵桁间距", "", 2520, "/", "结构布置"),
    make_param("货舱区全局", "0.10", "舱壁位置", "", r"data\2791配置表_20260714.xlsx", "/", "外部输入"),
    make_param("货舱区全局", "0.11", "船壳文件位置", "", "shape_2.igs", "/", "外部输入"),
    make_param("货舱区全局", "0.12", "舱段起始位置", "", "77700", "/", "外部输入"),
    make_param("货舱区全局", "0.13", "舱段结束位置", "", "334800", "/", "外部输入"),
    make_param("货舱区全局", "0.14", "舱室初始模型", "", "", "外部输入", "原始舱室 OCX/3docx；用于舱室几何联动"),
    make_param("货舱区全局", "0.15", "水舱文件位置", "", "", "外部输入", "水舱 IGES；应用 0.14 的 Y/Z 映射并单独导出"),
    make_param("1.双层底区域", "1.1", "强框间距", "", 4200, "12600等分或者按规则调整", "", True, 3, [4200, 4200, 4200]),
    make_param("1.双层底区域", "1.2", "纵骨间距1", "", 840, "纵桁间等分", "内底或外板", True, 3, [840, 840, 840]),
    make_param("1.双层底区域", "1.3", "纵骨间距2（水密）", "", 793, "等分", "纵桁", True, 3, [793, 793, 793]),
    make_param("1.双层底区域", "1.4", "纵骨间距2（非水密）", "", 850, "3-4分，不等分，中间850，其余考虑屈曲", "纵桁", True, 3, [850, 850, 850]),
    make_param("2.管弄区域", "2.1", "管弄宽度", "", 5460, "外部输入", ""),
    make_param("2.管弄区域", "2.2", "管弄肋板间距", "", 2100, "强框间等分", "接1.1", True, 2, [2100, 2100]),
    make_param("2.管弄区域", "2.3", "纵骨间距1", "", 910, "纵桁间等分", "", True, 3, [910]),
    make_param("2.管弄区域", "2.4", "纵骨间距2（水密）", "", 793, "等分", "", True, 3, [793, 793, 793]),
    make_param("2.管弄区域", "2.5", "纵骨间距2（非水密）", "", 850, "3-4分，不等分，中间850，其余考虑屈曲", "", True, 3, [850, 850, 850]),
    make_param("3.舷侧区域", "3.1", "2平台高度", "", "", "1、2895或者2592的3或4倍；2、与舱口围甲板在9000-10000之间", "", True),
    make_param("3.舷侧区域", "3.2", "3平台高度", "", "", "从4平台计，2895或者2592的3或4倍", "", True),
    make_param("3.舷侧区域", "3.3", "纵骨间距1", "", 800, "双壳宽度除以2或者3", "平台", True, 3, [800, 800, 800]),
    make_param("3.舷侧区域", "3.4", "纵骨间距2", "", 965, "2895或者2592除以3或者4", "内壳，接3.1和3.2", True, 3, [965, 965, 965]),
    make_param("4.服务通道", "4.1", "肋板间距", "", 6300, "12600等分", "", True, 2, [6300, 6300]),
    make_param("4.服务通道", "4.2", "主甲板纵骨间距", "", "从内至外：910,840", "外部输入", ""),
    make_param("4.服务通道", "4.3", "纵骨间距2", "", 965, "2平台-2平台上1层：平台间距除以3或者4", "内壳", True, 3, [965, 965, 965]),
    make_param("4.服务通道", "4.3", "纵骨间距2", "", 1447, "2平台上1层-2层：平台间距除以2或者4", "内壳", True, 2, [1447, 1447]),
    make_param("4.服务通道", "4.3", "纵骨间距2", "", 0, "2平台上2层-主甲板，根据板厚定", "内壳"),
    make_param("5.水密横舱壁", "5.1", "舱壁位置", "", "/", "外部输入", ""),
    make_param("5.水密横舱壁", "5.2", "垂直桁间距", "", 5040, "与内底纵桁对齐，2520的倍数", "", True, 2, [2520, 2520]),
    make_param("5.水密横舱壁", "5.3", "水平桁间距", "", 5790, "同舷侧纵骨对齐，2895或者2592的倍数", "", True, 2, [2895, 2895]),
    make_param("5.水密横舱壁", "5.4", "垂直筋间距", "", 840, "同内底纵骨间距1", ""),
    make_param("5.水密横舱壁", "5.5", "水平筋间距", "", 800, "同内壳纵骨间距1", ""),
    make_param("5.水密横舱壁", "5.6", "横向抗扭箱高度", "Y1", 3695, "外部输入", ""),
    make_param("5.水密横舱壁", "5.7", "横向抗扭箱水平骨材间距", "Y2", 780, "等分", "", True),
    make_param("6.主甲板上", "6.1", "舱口围面板及挂落的面积", "Z1", "", "外部输入，厚度、宽度比例", "厚度≤95"),
    make_param("6.主甲板上", "6.2", "主甲板角隅半径", "Z2", 760, "圆或椭圆", "与导轨的间隙要求"),
    make_param("7.机舱区域", "7.1", "机舱生成", "/", "是", "是/否", "纵桁取 y_list，纵骨按 1.2 均分数量，与货舱联动"),
    make_param("7.机舱区域", "7.2", "机舱程序目录", "/", "", "留空自动查找 engine_room/ 下的机舱包", "相对 MultiPlan 或方案 JSON"),
    make_param("7.机舱区域", "7.3", "机舱模板case", "/", "", "留空用 cases/engine_room_all_layers.json", "相对机舱程序目录"),
]


def assign_stable_keys(params: List[ParamDef]) -> None:
    seen: Dict[str, int] = {}
    for param in params:
        base_key = f"{param.serial}_{param.name}"
        count = seen.get(base_key, 0)
        param.key = base_key if count == 0 else f"{base_key}_{count}"
        seen[base_key] = count + 1


assign_stable_keys(PARAM_DEFS)


def default_flat_json() -> Dict[str, Any]:
    result: Dict[str, Any] = {}
    for param in PARAM_DEFS:
        result[param.key] = parse_scalar(param.default)
        if param.split:
            result[f"{param.key}_均分数量"] = parse_scalar(param.split_count)
            result[f"{param.key}_数值列表"] = (
                None
                if param.split_values is None
                else [parse_scalar(value_to_text(item)) for item in param.split_values]
            )
    return result
