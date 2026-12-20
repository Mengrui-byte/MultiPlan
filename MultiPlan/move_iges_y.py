#!/usr/bin/env python3
"""兼容已有 IGS 的单层 Y 坐标修改；源数据参数化生成请用 parametric_cargo_hold.py。

保持最小/最大 Y 不变，其他位置连续联动；本兼容命令不锁定中心线。
左右对称及固定中心线约束由参数化生成入口提供。
"""
import argparse
from pathlib import Path
import sys

from move_iges_z import DEFAULT_INPUT, modify


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, nargs="?", default=DEFAULT_INPUT)
    parser.add_argument("--from-y", type=float, required=True)
    parser.add_argument("--to-y", type=float, required=True)
    parser.add_argument("-o", "--output", type=Path)
    parser.add_argument("--tolerance-mm", type=float, default=1.0)
    parser.add_argument("--roundtrip-relative-limit", type=float, default=0.001)
    args = parser.parse_args()
    output = args.output or args.input.with_name(args.input.stem+f"_y{args.to_y:g}.igs")
    try:
        modify(args.input, output, args.from_y, args.to_y, args.tolerance_mm,
               args.roundtrip_relative_limit, axis="y")
    except Exception as exc:
        print(f"修改失败：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
