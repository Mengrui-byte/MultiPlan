"""无界面跑一遍货舱流程（预处理 + 生成），用于回归对比。

用法（在 MultiPlan/ 下）：
    python -m tests.regression.run_headless <方案.json> [--clip-to-hull]

--clip-to-hull：船壳只有一段时（如 data/shape_2.igs），在预处理算出 x_list 之后、算台阶面之前，
把舱段裁到船壳底部覆盖的范围，并按尾部对齐裁剪 1.1 / 4.1 分段列表。会改写传入的方案 JSON，请传副本。
"""
import argparse
import json
import sys
import time

# 本机 pythonocc 7.8 没有 7.9 的 TopoDS.Face/Edge/... 自由函数，映射到等价的 topods.*
import OCC.Core.TopoDS as _T
for _n in ("Face", "Edge", "Solid", "Wire", "Shell", "Vertex", "Compound"):
    if not hasattr(_T, _n):
        setattr(_T, _n, getattr(_T.topods, _n))

from multiplan.cargo import pipeline


def clip_x_list_to_hull(scheme_path):
    from multiplan.cargo.geometry.iges_z_query import make_igs_z_query
    scheme = json.load(open(scheme_path, encoding="utf-8"))
    hull = scheme["0.11_船壳文件位置"]
    query = make_igs_z_query(hull if "/" in hull else "data/" + hull)
    x_list = json.load(open("data/x_list.json", encoding="utf-8"))
    keep = [c for c in x_list if query(c[0] + 1.0, 0.0) and query(c[1] - 1.0, 0.0)]
    print(f"[regression] 船壳底部覆盖的舱段 {len(keep)}/{len(x_list)}: {keep}", flush=True)
    json.dump(keep, open("data/x_list.json", "w", encoding="utf-8"), indent=4)
    for key in ("1.1_强框间距_分段列表", "4.1_肋板间距_分段列表"):
        scheme[key] = scheme[key][-len(keep):]
    json.dump(scheme, open(scheme_path, "w", encoding="utf-8"), ensure_ascii=False, indent=2)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scheme")
    parser.add_argument("--clip-to-hull", action="store_true")
    args = parser.parse_args(argv)
    emit = lambda s: print(f"[status] {s}", flush=True)
    start = time.time()
    if args.clip_to_hull:
        original = pipeline.get_xlist_for_stage0

        def x_list_on_hull():
            original()
            clip_x_list_to_hull(args.scheme)
        pipeline.get_xlist_for_stage0 = x_list_on_hull
    try:
        pipeline.preprocess(json.load(open(args.scheme, encoding="utf-8")), emit)
        print(f"[pre done] {time.time() - start:.0f}s", flush=True)
        pipeline.generate(args.scheme, emit=emit)
    except Exception as exc:
        print(f"[gen FAILED] {exc}", flush=True)
        return 3
    print(f"[gen done] total {time.time() - start:.0f}s", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
