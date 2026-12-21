"""货舱方案 JSON → 机舱 engine_room 的桥接。

机舱包位于 ``MultiPlan/engine_room/<包目录>/``（内含 ``engine_room``、``jicang``、
``cases``）。本模块不修改机舱代码，只做三件事：

1. 读机舱包自带的 case（默认 ``cases/engine_room_all_layers.json``）作为模板。
   机舱独有的布置（肋位表、甲板分层、开孔、舱室、规则）都在模板里，由机舱一方维护。
2. 用货舱方案参数覆盖两边共用的项（联动项），见 ``LINKED_KEYS``：
   - ``y_list``（纵桁 Y）→ 机舱纵向强梁、舱室 Y_MAIN_* 规则；
   - ``y_list`` + ``1.2_纵骨间距1_均分数量`` → 甲板纵骨、舱室 Y_ORDINARY_* 规则；
   - 内壳 Y（``y_list`` 末项）→ 纵骨确认范围、内壳纵舱壁 Y；
   - 模板里按 Y 绑定的纵舱壁，Y 位置换成方案里同一编号纵桁/内壳的 Y。
   方案没给某项时保留模板原值，并记入映射记录。
3. 把生成的 case 写进运行目录，并用子进程运行 ``python -m engine_room``：
   机舱是长时间的 OCC 运算，子进程崩溃不会带走 GUI；机舱的 ``engine_room``、
   ``jicang`` 包也不会和货舱的同名目录混在一个进程里。

梁拱、双层底、平台高度目前按机舱配置表（机舱自己的标高）保留，不与货舱联动：
机舱各层甲板标高本来就和货舱不同，强行覆盖会让 H2860 船壳上建面失败。
"""
from __future__ import annotations

import copy
import json
import math
import os
import re
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

PROJECT_ROOT = Path(__file__).resolve().parent
ENGINE_ROOM_ROOT = PROJECT_ROOT / "engine_room"
DEFAULT_TEMPLATE = Path("cases") / "engine_room_all_layers.json"

# 方案 JSON 中控制机舱的键。都可选，缺省时按下面的默认值。
SCHEME_KEY_ENABLED = "7.1_机舱生成"            # 是/否
SCHEME_KEY_PACKAGE = "7.2_机舱程序目录"        # 相对 MultiPlan 或方案 JSON；空 = 自动查找
SCHEME_KEY_TEMPLATE = "7.3_机舱模板case"       # 相对机舱包目录；空 = cases/engine_room_all_layers.json

LINKED_KEYS = ("y_list", "1.2_纵骨间距1_均分数量")
TOL = 1e-6


class EngineRoomError(RuntimeError):
    """机舱桥接失败（配置、生成或子进程）。"""


# ---------------------------------------------------------------------------
# 路径
# ---------------------------------------------------------------------------

def _clean_path_text(value: Any) -> str:
    return str(value or "").strip().replace("\\", "/")


def find_package_dir(scheme: Mapping[str, Any], json_path: Optional[Path] = None) -> Path:
    """返回机舱包目录（同时含 ``engine_room/`` 与 ``jicang/`` 的目录）。"""
    raw = _clean_path_text(scheme.get(SCHEME_KEY_PACKAGE))
    candidates: List[Path] = []
    if raw:
        path = Path(raw).expanduser()
        if path.is_absolute():
            candidates.append(path)
        else:
            if json_path:
                candidates.append(Path(json_path).resolve().parent / path)
            candidates.append(PROJECT_ROOT / path)
    else:
        if ENGINE_ROOM_ROOT.is_dir():
            candidates.extend(sorted(p for p in ENGINE_ROOM_ROOT.iterdir() if p.is_dir()))
    found = [c.resolve() for c in candidates
             if (c / "engine_room" / "pipeline.py").is_file() and (c / "jicang").is_dir()]
    if not found:
        where = raw or str(ENGINE_ROOM_ROOT)
        raise EngineRoomError(f"找不到机舱程序目录（需同时含 engine_room/ 与 jicang/）：{where}")
    if not raw and len(found) > 1:
        names = ", ".join(p.name for p in found)
        raise EngineRoomError(f"{ENGINE_ROOM_ROOT} 下有多个机舱程序目录（{names}），请在 {SCHEME_KEY_PACKAGE} 指定。")
    return found[0]


def template_case_path(scheme: Mapping[str, Any], package_dir: Path) -> Path:
    raw = _clean_path_text(scheme.get(SCHEME_KEY_TEMPLATE))
    path = Path(raw) if raw else DEFAULT_TEMPLATE
    if not path.is_absolute():
        path = package_dir / path
    if not path.is_file():
        raise EngineRoomError(f"机舱模板 case 不存在：{path}")
    return path.resolve()


def is_enabled(scheme: Mapping[str, Any]) -> bool:
    """缺省或留空按“是”；只有明确填“否”才跳过机舱。"""
    value = scheme.get(SCHEME_KEY_ENABLED, "是")
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() not in {"否", "0", "false", "no"}


# ---------------------------------------------------------------------------
# 联动量推导
# ---------------------------------------------------------------------------

def _finite_list(values: Any, label: str) -> List[float]:
    if not isinstance(values, (list, tuple)) or not values:
        raise EngineRoomError(f"方案 {label} 必须是非空数值列表。")
    result = []
    for value in values:
        try:
            number = float(value)
        except (TypeError, ValueError):
            raise EngineRoomError(f"方案 {label} 含非数值：{value!r}") from None
        if not math.isfinite(number):
            raise EngineRoomError(f"方案 {label} 含非有限数值：{value!r}")
        result.append(round(number, 6))
    return result


def girder_offsets(scheme: Mapping[str, Any]) -> List[float]:
    """方案 ``y_list``：0 为中线，末项为内壳面；返回递增、去重后的列表。"""
    values = sorted(set(_finite_list(scheme.get("y_list"), "y_list")))
    if values[0] < -TOL:
        raise EngineRoomError("方案 y_list 只描述半船，不应有负值。")
    if len(values) < 2:
        raise EngineRoomError("方案 y_list 至少需要中线和一道纵桁。")
    return values


def division_count(scheme: Mapping[str, Any]) -> int:
    raw = scheme.get("1.2_纵骨间距1_均分数量", 3)
    try:
        count = int(raw)
    except (TypeError, ValueError):
        raise EngineRoomError(f"方案 1.2_纵骨间距1_均分数量 不是整数：{raw!r}") from None
    if count < 1:
        raise EngineRoomError("方案 1.2_纵骨间距1_均分数量 必须 ≥ 1。")
    return count


def longitudinal_positions(offsets: Sequence[float], count: int) -> List[float]:
    """相邻纵桁之间的内部等分点（与货舱 get_y_candidates 同一口径），不含纵桁本身。"""
    result: List[float] = []
    for left, right in zip(offsets, offsets[1:]):
        step = (right - left) / count
        result.extend(round(left + step * k, 6) for k in range(1, count))
    return result


def _num(value: float) -> Any:
    """整数值写成 int，保持 case 可读。"""
    rounded = round(value)
    return int(rounded) if abs(value - rounded) <= TOL else value


def _match_index(value: float, references: Sequence[float]) -> Optional[int]:
    for index, ref in enumerate(references):
        if abs(abs(value) - ref) <= TOL:
            return index
    return None


def _wall_id(y: float) -> str:
    return f"LONG-BULKHEAD-Y{_num(y):+}"


# ---------------------------------------------------------------------------
# case 生成
# ---------------------------------------------------------------------------

def _rebase_paths(case: Dict[str, Any], template_dir: Path, out_dir: Path) -> None:
    """模板里的相对路径相对模板目录；生成的 case 放在运行目录，改写成绝对路径。"""
    def fix(value):
        path = Path(value)
        return str(path if path.is_absolute() else (template_dir / path).resolve())

    for key in ("hull_igs", "opening_igs", "compartment_dir"):
        if case.get(key):
            case[key] = fix(case[key])
    if isinstance(case.get("layout_rules"), dict) and case["layout_rules"].get("source"):
        case["layout_rules"]["source"] = fix(case["layout_rules"]["source"])
    if isinstance(case.get("overview"), dict) and case["overview"].get("profile_rules_source"):
        case["overview"]["profile_rules_source"] = fix(case["overview"]["profile_rules_source"])
    if isinstance(case.get("compartment_stiffening"), dict) and case["compartment_stiffening"].get("source"):
        case["compartment_stiffening"]["source"] = fix(case["compartment_stiffening"]["source"])


def build_case(scheme: Mapping[str, Any], template: Mapping[str, Any]) -> Tuple[Dict[str, Any], List[str]]:
    """返回 (新 case, 映射记录)。只改联动项，其余保持模板原样。"""
    case = copy.deepcopy(dict(template))
    log: List[str] = []
    rules = case.get("layout_rules")
    if not isinstance(rules, dict):
        raise EngineRoomError("机舱模板缺少 layout_rules，无法联动纵桁/纵骨。")

    old_offsets = sorted(float(v) for v in rules["longitudinal_beam_offsets_mm"])
    new_offsets = girder_offsets(scheme)
    count = division_count(scheme)
    new_longis = longitudinal_positions(new_offsets, count)
    inner_hull = new_offsets[-1]

    def changed(label, old, new):
        if [round(float(v), 6) for v in old] != [round(float(v), 6) for v in new]:
            log.append(f"{label}：{list(map(_num, old))} → {list(map(_num, new))}")
        else:
            log.append(f"{label}：与模板一致 {list(map(_num, new))}")

    # 1. 纵向强梁 = 方案纵桁
    changed("纵向强梁 Y（方案 y_list）", old_offsets, new_offsets)
    rules["longitudinal_beam_offsets_mm"] = [_num(v) for v in new_offsets]

    # 2. 甲板纵骨 = 纵桁间等分
    pitches = rules.setdefault("deck_longitudinals", {})
    old_longis = pitches.get("positions_mm", [])
    changed(f"甲板纵骨 Y（纵桁间 {count} 等分）", old_longis, new_longis)
    pitches.pop("inner_limit_mm", None)
    pitches.pop("inner_pitch_mm", None)
    pitches.pop("outer_pitch_mm", None)
    pitches["positions_mm"] = [_num(v) for v in new_longis]
    old_extent = float(pitches.get("confirmed_max_abs_y_mm", old_offsets[-1]))
    pitches["confirmed_max_abs_y_mm"] = _num(inner_hull)
    if abs(old_extent - inner_hull) > TOL:
        log.append(f"纵骨确认范围：{_num(old_extent)} → {_num(inner_hull)}（内壳 Y）")
    pitches["basis"] = (f"由货舱方案生成：纵桁取 y_list，纵骨取相邻纵桁间 {count} 等分点"
                        "（1.2_纵骨间距1_均分数量），确认范围到内壳 y_list 末项。")

    # 3. 纵舱壁 Y：模板最外一道纵桁（=内壳）上的换成方案内壳 y_list 末项；
    #    其余落在模板第 i 道纵桁上的换成方案第 i 道纵桁。
    overview = case.get("overview")
    if isinstance(overview, dict):
        id_map: Dict[str, str] = {}
        outer = len(old_offsets) - 1
        for wall in overview.get("longitudinal_bulkheads", ()):
            old_y = float(wall["y_mm"])
            index = _match_index(old_y, old_offsets)
            if index is None:
                log.append(f"纵舱壁 {wall['id']} Y={_num(old_y)} 不在模板纵桁上，保持不变")
                continue
            if index == outer:
                new_index, what = len(new_offsets) - 1, "内壳"
            elif index < len(new_offsets) - 1:
                new_index, what = index, f"第 {index} 道纵桁"
            else:
                raise EngineRoomError(
                    f"纵舱壁 {wall['id']} 绑定模板第 {index} 道纵桁，方案 y_list 内壳以内只有 "
                    f"{len(new_offsets) - 1} 道。")
            new_y = math.copysign(new_offsets[new_index], old_y)
            new_id = _wall_id(new_y)
            id_map[wall["id"]] = new_id
            if abs(new_y - old_y) > TOL:
                log.append(f"纵舱壁 {wall['id']} → {new_id}（{what}）")
            wall["y_mm"] = _num(new_y)
            wall["id"] = new_id
        if id_map:
            overview["wall_bay_ids"] = [id_map.get(i, i) for i in overview.get("wall_bay_ids", ())]

    # 4. 舱室布筋规则：Y_MAIN_* 用纵桁，Y_ORDINARY_* 用纵骨，两舷对称
    main_values = [_num(v) for v in new_offsets] + [_num(-v) for v in new_offsets if v > TOL]
    ordinary_values = sorted([_num(-v) for v in new_longis] + [_num(v) for v in new_longis])
    for rule in (case.get("compartment_stiffening") or {}).get("rules", ()):
        if rule.get("value_axis") != "y":
            continue
        if rule["id"].startswith("Y_MAIN"):
            rule["values_mm"] = main_values
        elif rule["id"].startswith("Y_ORDINARY"):
            rule["values_mm"] = ordinary_values
    log.append(f"舱室 Y_MAIN_* / Y_ORDINARY_* 规则按新纵桁 {len(main_values)} 根、纵骨 {len(ordinary_values)} 根更新")

    return case, log


def validate_case(case_path: Path, package_dir: Path) -> None:
    """用机舱自己的 load_case 校验（model.py 不依赖 OCC，可在本进程导入）。"""
    code = (
        "import sys; from pathlib import Path; "
        "from engine_room.model import load_case; load_case(Path(sys.argv[1]))"
    )
    result = subprocess.run([sys.executable, "-c", code, str(case_path)], cwd=str(package_dir),
                            capture_output=True, text=True, encoding="utf-8", errors="replace")
    if result.returncode != 0:
        message = (result.stderr or result.stdout).strip().splitlines()
        raise EngineRoomError("机舱 case 校验失败：" + (message[-1] if message else f"退出码 {result.returncode}"))


def prepare_case(scheme: Mapping[str, Any], json_path: Optional[Path], out_dir: Path) -> Dict[str, Any]:
    """生成并校验机舱 case，返回 {'case_path', 'package_dir', 'log'}。不跑几何。"""
    package_dir = find_package_dir(scheme, json_path)
    template_path = template_case_path(scheme, package_dir)
    template = json.loads(template_path.read_text(encoding="utf-8-sig"))
    case, log = build_case(scheme, template)
    out_dir.mkdir(parents=True, exist_ok=True)
    _rebase_paths(case, template_path.parent, out_dir)
    case["description"] = f"{template.get('description', '')}（由货舱方案联动生成，模板 {template_path.name}）"
    case_path = out_dir / "engine_room_case.json"
    case_path.write_text(json.dumps(case, ensure_ascii=False, indent=2), encoding="utf-8")
    validate_case(case_path, package_dir)
    return {"case_path": case_path, "package_dir": package_dir, "template_path": template_path, "log": log}


# 子进程入口：等同于 python -m engine_room <case> --output-root <dir>。
# 机舱包自带离线依赖（wheels/ 里的 numpy、shapely），由它的 run_offline.prepare() 解包并加到 sys.path；
# 但 prepare() 只作用于当前进程，所以要在子进程里、导入 engine_room 之前调用。
# 当前解释器已装 shapely 时直接运行，不碰 wheels（例如非 Windows 或已 pip 安装的环境）。
_ENGINE_ROOM_LAUNCHER = """
import importlib.util, runpy, sys
if importlib.util.find_spec("shapely") is None:
    import run_offline
    run_offline.prepare()
sys.argv[0] = "engine_room"
runpy.run_module("engine_room", run_name="__main__", alter_sys=True)
"""


def run_engine_room(scheme: Mapping[str, Any], json_path: Optional[Path], out_dir: Path,
                    emit: Callable[[str], None] = print, python: Optional[str] = None) -> Dict[str, Any]:
    """生成 case 并运行机舱流程。返回 {'run_dir','preview','manifest','case_path','log'}。"""
    out_dir = Path(out_dir).resolve()
    prepared = prepare_case(scheme, json_path, out_dir)
    for line in prepared["log"]:
        emit(f"机舱联动：{line}")

    env = dict(os.environ)
    env["PYTHONPATH"] = str(prepared["package_dir"]) + os.pathsep + env.get("PYTHONPATH", "")
    env.setdefault("PYTHONIOENCODING", "utf-8")
    command = [python or sys.executable, "-c", _ENGINE_ROOM_LAUNCHER, str(prepared["case_path"]),
               "--output-root", str(out_dir)]
    emit("正在生成机舱结构，预计 1–2 分钟")
    before = {p.name for p in out_dir.iterdir() if p.is_dir()}
    process = subprocess.Popen(command, cwd=str(prepared["package_dir"]), env=env,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, encoding="utf-8", errors="replace")
    tail: List[str] = []
    assert process.stdout is not None
    for line in process.stdout:
        line = line.rstrip()
        if line:
            print(line, flush=True)
            tail = (tail + [line])[-20:]
    code = process.wait()
    if code != 0:
        # 机舱 pipeline 把原始异常包成 RuntimeError；取第一条 “xxxError: ” 行作为根因。
        causes = [l.strip() for l in tail if re.match(r"^\s*[\w.]+(Error|Exception): ", l)]
        raise EngineRoomError(f"机舱流程退出码 {code}：" + (causes[0] if causes else " | ".join(tail[-3:])))

    runs = [p for p in out_dir.iterdir() if p.is_dir() and p.name not in before and (p / "manifest.json").is_file()]
    if len(runs) != 1:
        raise EngineRoomError(f"机舱流程结束但找不到唯一的运行目录：{out_dir}")
    run_dir = runs[0]
    manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
    preview = run_dir / manifest["preview"]
    if not preview.is_file():
        raise EngineRoomError(f"机舱流程没有产出预览 IGS：{preview}")

    mapping = {
        "scheme_keys": {key: scheme.get(key) for key in LINKED_KEYS},
        "template_case": str(prepared["template_path"]),
        "generated_case": str(prepared["case_path"]),
        "package_dir": str(prepared["package_dir"]),
        "mapping_log": prepared["log"],
        "status": manifest.get("status"),
        "warnings": manifest.get("iges_readback", {}).get("warnings", []),
    }
    (out_dir / "engine_room.mapping.json").write_text(
        json.dumps(mapping, ensure_ascii=False, indent=2), encoding="utf-8")
    warnings = mapping["warnings"]
    emit(f"已生成机舱结构：{preview}" + (f"（{len(warnings)} 条回读警告，见 manifest.json）" if warnings else ""))
    return {"run_dir": run_dir, "preview": preview, "manifest": manifest,
            "case_path": prepared["case_path"], "log": prepared["log"]}


def default_output_dir() -> Path:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return PROJECT_ROOT / "data" / "engine_room_runs" / f"run_{stamp}"


def main(argv: Optional[Sequence[str]] = None) -> int:
    import argparse

    parser = argparse.ArgumentParser(description="按货舱方案 JSON 生成并运行机舱 case。")
    parser.add_argument("scheme", type=Path, help="货舱方案 JSON")
    parser.add_argument("--output", type=Path, help="输出目录，默认 data/engine_room_runs/run_<时间>")
    parser.add_argument("--case-only", action="store_true", help="只生成并校验 case，不跑几何")
    args = parser.parse_args(argv)
    scheme = json.loads(args.scheme.read_text(encoding="utf-8"))
    out_dir = (args.output or default_output_dir()).resolve()
    if args.case_only:
        prepared = prepare_case(scheme, args.scheme, out_dir)
        for line in prepared["log"]:
            print(f"机舱联动：{line}")
        print(f"case 已生成并通过校验：{prepared['case_path']}")
        return 0
    run_engine_room(scheme, args.scheme, out_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
