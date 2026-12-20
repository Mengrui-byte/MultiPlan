from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.TopoDS import TopoDS_Compound, TopoDS_Shape
from OCC.Core.BRep import BRep_Builder


def read_iges(path: str) -> TopoDS_Shape:
    """读取单个IGES文件"""
    reader = IGESControl_Reader()
    status = reader.ReadFile(path)
    if status != 1:
        raise RuntimeError(f"无法读取文件: {path} (status={status})")
    reader.TransferRoots()
    shape = reader.OneShape()
    return shape


def merge_iges_to_compound(file_list: list[str]) -> TopoDS_Compound:
    """将多个IGES文件合并为Compound"""
    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    
    for path in file_list:
        print(f"读取: {path}")
        shape = read_iges(path)
        builder.Add(compound, shape)
        print(f"  已添加 shape 类型: {shape.ShapeType()}")
    
    return compound


def write_iges(shape: TopoDS_Shape, path: str, unit: str = "MM") -> None:
    """写入IGES文件"""
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", unit)
    writer.AddShape(shape)
    writer.Write(path)
    print(f"输出: {path}")


def merge_iges_files(file_list: list[str], output_path: str, unit: str = "MM") -> None:
    """主函数：合并多个IGES文件"""
    if not file_list:
        raise ValueError("文件列表不能为空")
    
    compound = merge_iges_to_compound(file_list)
    write_iges(compound, output_path, unit)
    print(f"成功合并 {len(file_list)} 个文件")