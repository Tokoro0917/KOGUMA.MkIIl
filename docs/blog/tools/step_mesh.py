"""STEP を部品ごとの三角形メッシュにして JSON に書き出す(ブラウザで描くため)。"""
import json
import sys

from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool

doc = TDocStd_Document(TCollection_ExtendedString("doc"))
reader = STEPCAFControl_Reader()
reader.SetNameMode(True)
reader.ReadFile(sys.argv[1])
reader.Transfer(doc)
tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())


def label_name(lab):
    attr = TDataStd_Name()
    if lab.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return ""


# 部品の名前(経路のどこかに入っていればよい) → 分類
GROUPS = [
    ("led", ["弾丸型LED", "砲丸LED"]),
    ("sensor", ["センサホルダ", "センサまとめ"]),
    ("tire", ["コンポーネント1", "Component1"]),
    ("wheel", ["ホイール"]),
    ("gear", ["Spur Gear", "歯車", "スパーギア"]),
    ("motor", ["NFP-D0816S"]),
    ("encoder", ["エンコーダ", "TSSOP14", "磁石", "LF-630", "平行ピン"]),
    ("fan", ["吸引ファン", "一次スカート"]),
    ("suction", ["吸引モータ", "8520", "吸引モーター抑え"]),
    ("battery", ["Lipo"]),
    ("pcb", ["基板2", "基板3"]),
    ("carbon", ["底板"]),
    ("mount", ["モーターマウント", "足回り"]),
]


def group_of(path):
    text = "/".join(path)
    for group, keys in GROUPS:
        for key in keys:
            if key in text:
                return group
    return "other"


parts = []


def add_shape(shape, path):
    BRepMesh_IncrementalMesh(shape, 0.08, False, 0.35, True)
    positions = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            trsf = loc.Transformation()
            pts = []
            for i in range(1, tri.NbNodes() + 1):
                p = tri.Node(i).Transformed(trsf)
                pts.append((round(p.X(), 3), round(p.Y(), 3), round(p.Z(), 3)))
            reverse = face.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                if reverse:
                    b, c = c, b
                for k in (a, b, c):
                    positions.extend(pts[k - 1])
        explorer.Next()
    if positions:
        parts.append({"name": path[-1], "group": group_of(path), "pos": positions})


def walk(lab, loc, path):
    if tool.IsAssembly_s(lab):
        comps = Sequence_TDF_Label()
        tool.GetComponents_s(lab, comps)
        for i in range(1, comps.Length() + 1):
            comp = comps.Value(i)
            ref = TDF_Label()
            tool.GetReferredShape_s(comp, ref)
            walk(ref, loc.Multiplied(tool.GetLocation_s(comp)), path + [label_name(comp), label_name(ref)])
    else:
        add_shape(tool.GetShape_s(lab).Located(loc), path + [label_name(lab)])


tops = Sequence_TDF_Label()
tool.GetFreeShapes(tops)
for i in range(1, tops.Length() + 1):
    walk(tops.Value(i), TopLoc_Location(), [label_name(tops.Value(i))])

json.dump(parts, open(sys.argv[2], "w"))
total = sum(len(p["pos"]) // 9 for p in parts)
print("parts", len(parts), "triangles", total)
from collections import Counter
print(Counter(p["group"] for p in parts))
