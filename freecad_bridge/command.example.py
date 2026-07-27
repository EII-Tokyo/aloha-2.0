import math
import os

import FreeCAD as App

try:
    import FreeCADGui as Gui
except Exception:
    Gui = None

try:
    import Import
except Exception:
    Import = None

try:
    import Mesh
except Exception:
    Mesh = None


ASSET_DIR = "/home/eii/aloha-2.0/freecad_bridge/assets"
FOLLOWER_STEP = os.path.join(
    ASSET_DIR, "rebot_b601_dm", "reBot_B601_DM_v1.1_20260425.step"
)
LEADER_MESH_DIR = os.path.join(ASSET_DIR, "stararm102", "meshes")


def deg(rad):
    return rad * 180.0 / math.pi


def clear_doc(doc):
    for obj in list(doc.Objects):
        doc.removeObject(obj.Name)


def placement_mm(x, y, z, roll=0, pitch=0, yaw=0):
    return App.Placement(
        App.Vector(x * 1000.0, y * 1000.0, z * 1000.0),
        App.Rotation(deg(yaw), deg(pitch), deg(roll)),
    )


def add_label(doc, text, position):
    label = doc.addObject("App::Annotation", text.replace(" ", "_"))
    label.LabelText = text
    label.Position = App.Vector(*position)
    return label


def color_object(obj, color):
    try:
        obj.ViewObject.ShapeColor = color
    except Exception:
        pass


def get_or_create_doc(name):
    existing = App.getDocument(name) if name in App.listDocuments() else None
    doc = existing or App.newDocument(name)
    doc.Label = name
    clear_doc(doc)
    return doc


def build_follower_doc():
    doc = get_or_create_doc("Follower_reBot_B601_DM")
    if Import is None:
        add_label(doc, "Follower STEP import module unavailable", (0, -220, 420))
        return doc

    before = set(obj.Name for obj in doc.Objects)
    Import.insert(FOLLOWER_STEP, doc.Name)
    imported = [obj for obj in doc.Objects if obj.Name not in before]

    group = doc.addObject("App::DocumentObjectGroup", "Follower_reBot_B601_DM_STEP")
    for obj in imported:
        group.addObject(obj)
        color_object(obj, (0.45, 0.47, 0.48))

    add_label(doc, "Follower: reBot B601 DM official STEP", (-220, -220, 420))
    doc.recompute()
    return doc


def add_leader_mesh(doc, link_name, parent_placement):
    if Mesh is None:
        return None

    path = os.path.join(LEADER_MESH_DIR, link_name + ".STL")
    mesh = Mesh.Mesh(path)
    mesh.scale(1000.0)

    obj = doc.addObject("Mesh::Feature", link_name)
    obj.Mesh = mesh
    obj.Placement = parent_placement
    try:
        obj.ViewObject.ShapeColor = (0.88, 0.88, 0.84)
    except Exception:
        pass
    return obj


def build_leader_doc():
    doc = get_or_create_doc("Leader_StarArm102_LD")
    if Mesh is None:
        add_label(doc, "Leader STL import module unavailable", (0, -220, 420))
        return doc

    placements = {}
    placements["base_link"] = App.Placement(App.Vector(0, 0, 0), App.Rotation(0, 0, 0))
    placements["link1"] = placements["base_link"].multiply(
        placement_mm(0, 0, 0.0283500000000012, 0, 0, 0)
    )
    placements["link2"] = placements["link1"].multiply(
        placement_mm(
            0.000100000000001007,
            0,
            0.0620250000000017,
            -1.5707963267949,
            0,
            3.14159265358979,
        )
    )
    placements["link3"] = placements["link2"].multiply(
        placement_mm(
            0.120565306190578,
            -0.0100999999999999,
            0.0259999999999978,
            0,
            0,
            -1.5707963267949,
        )
    )
    placements["link4"] = placements["link3"].multiply(
        placement_mm(
            0.0162194771204603,
            -0.107604056191361,
            -0.0259999999999976,
            0,
            0,
            -1.5707963267949,
        )
    )
    placements["link5"] = placements["link4"].multiply(
        placement_mm(0.0350000000000005, -0.0013799999999997, 0, -1.57079632679489, 0, 0)
    )
    placements["link6"] = placements["link5"].multiply(
        placement_mm(0.15168, 0, 0.005225, -1.5708, 0, -1.5708)
    )
    placements["link7_left"] = placements["link6"].multiply(
        placement_mm(0.012325, 0, -0.07313, 1.5708, -1.5708, 0)
    )
    placements["link7_right"] = placements["link6"].multiply(
        placement_mm(-0.009675, 0, -0.07313, 1.5708, -1.5708, 0)
    )

    group = doc.addObject("App::DocumentObjectGroup", "Leader_StarArm102_LD_STL_URDF")
    for link_name in (
        "base_link",
        "link1",
        "link2",
        "link3",
        "link4",
        "link5",
        "link6",
        "link7_left",
        "link7_right",
    ):
        obj = add_leader_mesh(doc, link_name, placements[link_name])
        if obj:
            group.addObject(obj)

    add_label(doc, "Leader: Star Arm 102-LD STL/URDF zero pose", (-220, -220, 420))
    doc.recompute()
    return doc


build_mode = globals().get("BUILD_MODE", "none")

leader_doc = None
follower_doc = None
if build_mode in ("leader", "both"):
    leader_doc = build_leader_doc()
if build_mode in ("follower", "both"):
    follower_doc = build_follower_doc()

if Gui and (leader_doc or follower_doc):
    active_doc = leader_doc or follower_doc
    Gui.ActiveDocument = Gui.getDocument(active_doc.Name)
    Gui.activeDocument().activeView().viewAxometric()
    Gui.SendMsgToActiveView("ViewFit")
