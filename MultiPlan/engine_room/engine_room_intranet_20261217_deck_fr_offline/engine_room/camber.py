"""Construct a three-piece upper deck, keeping the existing plan-view trim mask."""
from dataclasses import replace
from math import atan2

from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.TopoDS import topods
from OCC.Core.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from jicang.hull_plane_facesV2 import build_hull_faces, face_area, HullPlaneError
from jicang.platform_compartment_linesV2 import unique_subshapes


def _clip(face, tool, label, tol):
    op = BRepAlgoAPI_Common()
    from OCC.Core.TopTools import TopTools_ListOfShape
    args, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
    args.Append(face)
    tools.Append(tool)
    op.SetArguments(args)
    op.SetTools(tools)
    op.SetFuzzyValue(tol)
    op.SetNonDestructive(True)
    op.Build()
    if not op.IsDone() or op.HasErrors() or op.Shape().IsNull():
        raise HullPlaneError(f"{label} 梁拱裁剪失败。")
    faces = unique_subshapes(op.Shape(), TopAbs_FACE)
    if len(faces)!=1 or not BRepCheck_Analyzer(faces[0]).IsValid():
        raise HullPlaneError(f"{label} 梁拱有效板面数量异常，得到 {len(faces)} 片。")
    return faces[0]


def _wing(hull, deck, first, last, tol):
    """Rotate the shell rigidly about X for an exact inclined intersection."""
    y0,z0 = first
    y1,z1 = last
    rotate = gp_Trsf()
    rotate.SetRotation(gp_Ax1(gp_Pnt(0.,y0,z0),gp_Dir(1.,0.,0.)), -atan2(z1-z0,y1-y0))
    flat_shell = BRepBuilderAPI_Transform(hull,rotate,False).Shape()
    end = gp_Pnt(0.,y1,z1).Transformed(rotate).Y()
    # Extend on the outboard side so that even a shell at the design
    # endpoint splits the cutting plane. The final strip is bounded below.
    limits = (min(y0-1.,deck.y_bounds_mm[0]),end) if y1<0 else (y0,max(end+1.,deck.y_bounds_mm[1]))
    result, = build_hull_faces(flat_shell,"z",[(deck.seed_xy_mm[0],(y0+end)/2,z0)],
                               {"x":deck.x_bounds_mm,"y":limits},tolerance=tol,method="split")
    undo = rotate.Inverted()
    face = topods.Face(BRepBuilderAPI_Transform(result.face,undo,False).Shape())
    return replace(result,face=face,center=gp_Pnt(*result.center).Transformed(undo).Coord())


def build_camber(hull, deck, original, trimmed, profile, tol):
    """Retain true X,Y coordinates for the trim, stations and longitudinal axes."""
    mask = None
    if trimmed is not None:
        # The edge module still operates once, at the configured reference
        # elevation. Extrusion transfers its XY footprint to each sloping face.
        depth = max(abs(z-deck.z_mm) for _,z in profile)+10.
        move = gp_Trsf()
        move.SetTranslation(gp_Vec(0.,0.,-depth))
        lower = BRepBuilderAPI_Transform(trimmed.face,move,False).Shape()
        mask = BRepPrimAPI_MakePrism(lower,gp_Vec(0.,0.,2*depth),True).Shape()
    for i,(first,last) in enumerate(zip(profile,profile[1:]),1):
        name = f"{deck.panel_id}-C{i:02d}"
        y0,z0 = first
        y1,z1 = last
        raw = original if abs(z1-z0)<=tol else _wing(hull,deck,first,last,tol)
        clip = BRepPrimAPI_MakeBox(gp_Pnt(deck.x_bounds_mm[0]-10.,y0,min(z0,z1)-10.),
                                   gp_Pnt(deck.x_bounds_mm[1]+10.,y1,max(z0,z1)+10.)).Shape()
        full = _clip(raw.face,clip,name,tol)
        face = _clip(full,mask,name,tol) if mask is not None else full
        requests = tuple(line for line in deck.lines if line.axis!="y" or
                         y0-tol<=line.position_mm<=y1+tol and (i==1 or line.position_mm>y0+tol))
        piece = replace(deck,panel_id=name,parent_panel_id=deck.panel_id,
                        seed_xy_mm=(deck.seed_xy_mm[0],(y0+y1)/2),y_bounds_mm=(y0,y1),
                        z_mm=z0,camber_yz_mm=(first,last),lines=requests)
        yield piece,replace(raw,face=face,area=face_area(face)),full

