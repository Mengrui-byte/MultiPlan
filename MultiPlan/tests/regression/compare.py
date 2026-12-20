"""比对两次运行的指纹（snapshot.py 的输出）。

用法：python tests/regression/compare.py <基线.json> <本次.json>
有差异时退出码 1。
"""
import json
import sys

# 同一份代码连续跑两次也会变的产物（写出顺序/随机 id 不稳定），不参与比对
UNSTABLE = {
    "B3_L1_ERER.igs", "B4_L2_ERES.igs", "section_curves.igs",
    "data/cabin_runs/cabin_X/cabin.mapping.json", "data/cabin_runs/cabin_X/cabin.report.json",
}


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    base, current = (json.load(open(p, encoding="utf-8")) for p in argv[:2])
    keys = (set(base) | set(current)) - UNSTABLE
    bad = sorted(k for k in keys if base.get(k) != current.get(k))
    print(f"回归：比对 {len(keys)} 个产物，差异 {len(bad)}")
    for k in bad:
        print("  ", k, base.get(k, "缺失"), "|", current.get(k, "缺失"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
