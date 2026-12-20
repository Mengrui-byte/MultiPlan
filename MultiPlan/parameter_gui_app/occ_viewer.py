from typing import Optional


qtViewer3d = None
IGESControl_Reader = None
STEPControl_Reader = None
IFSelect_RetDone = None
BRep_Tool = None
TopAbs_VERTEX = None
topods = None
OCC_IMPORT_ERROR: Optional[Exception] = None

try:
    from OCC.Display.backend import load_backend

    load_backend("pyqt5")
    try:
        from OCC.Display.qtDisplay import qtViewer3d
    except ImportError:
        from OCC.Display.qt_display import qtViewer3d

    from OCC.Core.BRep import BRep_Tool
    from OCC.Core.IGESControl import IGESControl_Reader
    from OCC.Core.IFSelect import IFSelect_RetDone
    from OCC.Core.STEPControl import STEPControl_Reader
    from OCC.Core.TopAbs import TopAbs_VERTEX
    from OCC.Core.TopoDS import topods
except Exception as exc:  # Keep the parameter GUI usable without pythonocc-core.
    OCC_IMPORT_ERROR = exc
    qtViewer3d = None
