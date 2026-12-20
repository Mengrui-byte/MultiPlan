"""Command-line entry point for a configured engine-room preview."""

import argparse
import json
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description="生成机舱甲板、开孔、舱室布筋及局部骨架合成 IGS。")
    parser.add_argument("case", type=Path, help="样例配置 JSON 路径")
    parser.add_argument("--output-root", type=Path, default=Path("runs"), help="独立运行目录的上级路径")
    parser.add_argument("--open-freecad", action="store_true", help="在 FreeCAD 打开分组的总览验收模型")
    parser.add_argument("--freecad-exe", type=Path, help="FreeCAD 程序路径，默认从 PATH 查找")
    args = parser.parse_args()

    from .pipeline import run_pipeline

    run_dir = run_pipeline(args.case, args.output_root)
    manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
    preview = run_dir / manifest["preview"]
    if manifest["status"] == "preview_with_warnings":
        warnings = manifest["iges_readback"]["warnings"]
        print(f"看模 IGS 已生成，有 {len(warnings)} 条回读警告：{preview}")
        print(f"构件和失败原因见 {run_dir / 'manifest.json'} 的 iges_readback.warnings。")
    else:
        print(f"预览 IGS 已通过回读检查：{preview}")
    if args.open_freecad:
        if not manifest["iges_readback"].get("naming"):
            parser.error("分类验收需要采用带构件编号的总览案例。")
        from .freecad_review import launch_review

        launch_review(preview, args.freecad_exe)


if __name__ == "__main__":
    main()
