"""12.17 七层总览离线入口。只在当前进程使用本地依赖。"""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import sysconfig
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parent
WHEELS = ROOT / "wheels"
CASE = ROOT / "cases" / "engine_room_all_layers.json"


def unpack(name, version, tag):
    filename = f"{name}-{version}-{tag}-{tag}-win_amd64.whl"
    path = WHEELS / filename
    hashes = json.loads((WHEELS / "sha256.json").read_text(encoding="utf-8-sig"))
    if not path.is_file() or filename not in hashes:
        raise RuntimeError(f"缺少 {filename}，请完整解压离线包。")
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != hashes[filename]:
        raise RuntimeError(f"{filename} 的 SHA-256 校验未通过，请重新传输离线包。")
    # These pinned Windows wheels store all importable files at the top level.
    base = ROOT / ".offline" / tag
    target = base / (name + "-" + digest[:12])
    if not (target / ".ready").is_file():
        base.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=base) as tmp:
            stage = Path(tmp) / "lib"
            with zipfile.ZipFile(path) as z:
                for entry in z.infolist():
                    part = Path(entry.filename)
                    if part.anchor or ".." in part.parts or part.parts[0].endswith(".data"):
                        raise RuntimeError(f"不支持的依赖路径 {part}")
                    z.extract(entry, stage)
            (stage / ".ready").write_text(digest, encoding="ascii")
            try:
                stage.rename(target)
            except FileExistsError:
                if not (target / ".ready").is_file():
                    raise
    sys.path.insert(0, str(target))
    return target


def prepare():
    py = sys.version_info[:2]
    print(f"Python {sys.version.split()[0]}   {sys.executable}", flush=True)
    if (sys.implementation.name != "cpython" or not (3, 10) <= py <= (3, 14)
            or sysconfig.get_platform() != "win-amd64" or sysconfig.get_config_var("Py_GIL_DISABLED")):
        raise RuntimeError("此包适用 Windows x64 标准版 CPython 3.10 至 3.14。请切换到原来的 PythonOCC 环境。")
    tag = f"cp{py[0]}{py[1]}"
    if importlib.util.find_spec("numpy") is None:
        unpack("numpy", "1.26.4" if py <= (3, 12) else "2.3.5", tag)
    import numpy
    print(f"NumPy {numpy.__version__}   {numpy.__file__}")
    if tuple(map(int, numpy.__version__.split(".")[:2])) < (1, 21):
        raise RuntimeError("已有 NumPy 版本低于 1.21，请使用兼容的 PythonOCC 环境。")
    local = unpack("shapely", "2.1.2", tag)
    import shapely
    if not Path(shapely.__file__).resolve().is_relative_to(local) or shapely.__version__ != "2.1.2":
        raise RuntimeError("启动时已预加载其他 Shapely，请关闭交互式解释器，在命令行重试。")
    print(f"Shapely {shapely.__version__}   GEOS {shapely.geos_version_string}   {shapely.__file__}")
    from shapely import build_area, get_parts, set_precision, union_all
    from shapely.geometry import LineString
    from shapely.ops import polygonize
    from shapely.affinity import affine_transform
    outline = LineString([(0, 0), (0, 300), (1000, 300), (1000, 0), (0, 0)])
    linework = set_precision(union_all([outline]), 0.01)
    panel = affine_transform(build_area(linework), [1, 0, 0, 1, 50, 0])
    if panel.area != 300000 or len(list(polygonize(get_parts(linework)))) != 1:
        raise RuntimeError("板格几何运算自检失败。")
    print("Shapely 板格运算通过。", flush=True)


def main():
    if sys.argv[1:] in (["--help"], ["-h"]):
        print("python run_offline.py [--check | --test | --output-root DIR] [--open-freecad --freecad-exe EXE]")
        return
    try:
        prepare()
        if importlib.util.find_spec("OCC") is None:
            raise RuntimeError("找不到 PythonOCC。请在之前能运行机舱程序的 PythonOCC 环境内执行，不要切到系统默认 Python。")
        import OCC
        from engine_room import pipeline, all_spacing, wall_spacing
        print("PythonOCC", getattr(OCC, "VERSION", "已导入"), OCC.__file__, flush=True)
    except (ImportError, OSError, RuntimeError, ValueError, zipfile.BadZipFile) as exc:
        raise SystemExit(f"离线检查未通过。{exc}") from exc
    if sys.argv[1:] == ["--check"]:
        case = pipeline.load_case(CASE)
        print(f"离线检查通过。七层配置已读取，舱室数 {len(case.compartments)}。未生成模型。")
        return
    if sys.argv[1:] == ["--test"]:
        import unittest
        tests = unittest.defaultTestLoader.discover(str(ROOT), pattern="test_*.py")
        result = unittest.TextTestRunner(verbosity=2).run(tests)
        raise SystemExit(0 if result.wasSuccessful() and result.testsRun else 1)
    from engine_room.__main__ import main as generate
    sys.argv.insert(1, str(CASE))
    generate()


if __name__ == "__main__":
    main()
