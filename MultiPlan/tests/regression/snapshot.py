"""一次运行产出的指纹。

- IGES：OCC 读入后按面/边统计：数量、总面积/总长、包围盒（四舍五入到 0.01 mm），
  再把每个面的 (面积, 质心) 排序后哈希 —— 与实体写出顺序无关。
- JSON：递归去掉时间戳类键后规范化哈希。
- 诊断目录（*_diagnostics、cabin_runs 下的 topology_diagnostics）不比。
"""
import hashlib, json, os, re, sys
from OCC.Core.IGESControl import IGESControl_Reader
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE
from OCC.Core.GProp import GProp_GProps
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.Message import Message_Gravity
from OCC.Core.Message import message
for pr in [message.DefaultMessenger().Printers().First()] if message.DefaultMessenger().Printers().Length() else []:
    pr.SetTraceLevel(Message_Gravity.Message_Fail)

root, since, out = sys.argv[1], os.path.getmtime(sys.argv[2]), sys.argv[3]
SKIP_KEYS = {'generated_at', 'created_at', 'timestamp', 'source_path', 'output_dir', 'source'}
R = lambda v: round(v, 2) + 0.0

def iges_fp(path):
    r = IGESControl_Reader()
    if r.ReadFile(path) != IFSelect_RetDone: return 'unreadable'
    r.TransferRoots(); shape = r.OneShape()
    if shape is None or shape.IsNull(): return 'empty'
    faces = []
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        p = GProp_GProps(); brepgprop.SurfaceProperties(ex.Current(), p); c = p.CentreOfMass()
        faces.append((R(p.Mass()), R(c.X()), R(c.Y()), R(c.Z()))); ex.Next()
    edges = []
    if not faces:
        ex = TopExp_Explorer(shape, TopAbs_EDGE)
        while ex.More():
            p = GProp_GProps(); brepgprop.LinearProperties(ex.Current(), p); c = p.CentreOfMass()
            edges.append((R(p.Mass()), R(c.X()), R(c.Y()), R(c.Z()))); ex.Next()
    box = Bnd_Box()
    try:
        brepbndlib.Add(shape, box); b = [R(v) for v in box.Get()] if not box.IsVoid() else []
    except Exception: b = []
    items = sorted(faces) + sorted(edges)
    return f"f{len(faces)} e{len(edges)} bbox{b} " + hashlib.md5(repr(items).encode()).hexdigest()[:12]

def clean(o):
    if isinstance(o, dict): return {k: clean(v) for k, v in o.items() if k not in SKIP_KEYS}
    if isinstance(o, list): return [clean(v) for v in o]
    if isinstance(o, float): return R(o)
    return o

res = {}
for dp, dn, fn in os.walk(root):
    dn[:] = [d for d in dn if d not in ('engine_room', '__pycache__') and not d.endswith('_diagnostics') and 'diagnostics' not in d]
    for f in fn:
        p = os.path.join(dp, f)
        if os.path.getmtime(p) < since or not f.endswith(('.igs', '.iges', '.json')): continue
        rel = re.sub(r'cabin_[0-9a-f]{8}', 'cabin_X', os.path.relpath(p, root))
        if f.endswith(('.igs', '.iges')):
            res[rel] = iges_fp(p)
        else:
            try: res[rel] = hashlib.md5(json.dumps(clean(json.load(open(p, encoding='utf-8'))), sort_keys=True, ensure_ascii=False).encode()).hexdigest()[:12]
            except Exception as e: res[rel] = 'badjson'
json.dump(res, open(out, 'w'), indent=1, sort_keys=True, ensure_ascii=False)
print(len(res), 'files')
