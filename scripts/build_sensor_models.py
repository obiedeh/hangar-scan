"""Build the 3D models of the two commercial sensors that the viewer shows (needs Blender 4).

Usage:  blender -b -P scripts/build_sensor_models.py -- web/static/models

* ``leica_rtc360.glb``: Leica RTC360 laser scanner. Shape and positions are measured from the
  dimensioned front and side views and the component drawing in the instrument's user manual
  (sections 2.4 and 6.6; 120 x 240 x 230 mm): two-tone fork body, rotating mirror drum, antennas,
  HDR and tracking cameras, cooling slots, touch screen and quick-release base.
* ``sick_dl100.glb``: SICK DL100-21AA2112 distance sensor, from the dimensional drawing in its
  data sheet (69.4 x 82.5 x 119.9 mm): die-cast housing with sloped optics window, four M12
  connectors, display and alignment bracket.

Both files are in metres with z up. The RTC360 origin is the centre of its base and its
optical centre is 0.154 m above that. The DL100 measures along +x from its origin.
"""

import math
import os
import sys

import bmesh
import bpy

MM = 0.001
_mats: dict = {}


def mat(name, rgb, rough=0.55, metal=0.0, glow=0.0):
    """Principled material, shared by name."""
    if name not in _mats:
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        b = m.node_tree.nodes["Principled BSDF"]
        b.inputs["Base Color"].default_value = (*rgb, 1)
        b.inputs["Roughness"].default_value = rough
        b.inputs["Metallic"].default_value = metal
        if glow:
            b.inputs["Emission Color"].default_value = (*rgb, 1)
            b.inputs["Emission Strength"].default_value = glow
        _mats[name] = m
    return _mats[name]


def obj(name, bm, material):
    """Scene object from a bmesh given in millimetres."""
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(material)
    o = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(o)
    return o


def prism(name, outline, axis, a, b, material, bevel=0.0, seg=3):
    """Extrude a 2D outline along ``axis`` ('x', 'y' or 'z') from ``a`` to ``b``; optional rounded edges."""
    put = {"x": lambda u, v, w: (w, u, v), "y": lambda u, v, w: (u, w, v), "z": lambda u, v, w: (u, v, w)}[axis]
    bm = bmesh.new()
    lo = [bm.verts.new(put(u, v, a)) for u, v in outline]
    hi = [bm.verts.new(put(u, v, b)) for u, v in outline]
    n = len(outline)
    bm.faces.new(lo)
    bm.faces.new(hi)
    for i in range(n):
        bm.faces.new((lo[i], lo[(i + 1) % n], hi[(i + 1) % n], hi[i]))
    o = obj(name, bm, material)
    if bevel:
        m = o.modifiers.new("bevel", "BEVEL")
        m.width, m.segments, m.limit_method, m.angle_limit = bevel, seg, "ANGLE", math.radians(25)
        apply(o)
    return o


def box(name, x, y, z, material, bevel=0.0):
    """Box from (min, max) pairs on each axis."""
    return prism(name, [(x[0], y[0]), (x[1], y[0]), (x[1], y[1]), (x[0], y[1])], "z", z[0], z[1], material, bevel)


def cyl(name, axis, centre, r, a, b, material, n=48, bevel=0.0, r2=None):
    """Cylinder (or cone frustum with end radius ``r2``) along ``axis``; ``centre`` holds the other two coordinates."""
    ring = [(math.cos(2 * math.pi * i / n), math.sin(2 * math.pi * i / n)) for i in range(n)]
    o = prism(name, [(centre[0] + r * c, centre[1] + r * s) for c, s in ring], axis, a, b, material)
    if r2 is not None:
        k = {"x": 0, "y": 1, "z": 2}[axis]
        rest = [i for i in range(3) if i != k]
        for v in o.data.vertices:
            if abs(v.co[k] - b) < 1e-6:
                for i, c in zip(rest, centre):
                    v.co[i] = c + (v.co[i] - c) * r2 / r
    if bevel:
        m = o.modifiers.new("bevel", "BEVEL")
        m.width, m.segments, m.limit_method, m.angle_limit = bevel, 3, "ANGLE", math.radians(50)
        apply(o)
    return o


def apply(o):
    """Apply every modifier of ``o``."""
    bpy.context.view_layer.objects.active = o
    for m in list(o.modifiers):
        bpy.ops.object.modifier_apply({"object": o}, modifier=m.name) if bpy.app.version < (4, 0) else None
        if bpy.app.version >= (4, 0):
            with bpy.context.temp_override(object=o, active_object=o):
                bpy.ops.object.modifier_apply(modifier=m.name)


def cut(o, *tools):
    """Subtract the tool objects from ``o`` and delete them."""
    for t in tools:
        m = o.modifiers.new("cut", "BOOLEAN")
        m.operation, m.solver, m.object = "DIFFERENCE", "EXACT", t
        apply(o)
        bpy.data.objects.remove(t, do_unlink=True)
    return o


def export(path):
    """Smooth-shade by angle, scale to metres and write one GLB with z up; then clear the scene."""
    for o in bpy.context.scene.objects:
        o.data.transform(__import__("mathutils").Matrix.Scale(MM, 4))
        for p in o.data.polygons:
            p.use_smooth = True
        o.data.use_auto_smooth = True
        o.data.auto_smooth_angle = math.radians(32)
    bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", export_yup=False, export_apply=True)
    for o in list(bpy.context.scene.objects):
        bpy.data.objects.remove(o, do_unlink=True)


def rtc360():
    """Leica RTC360: x is depth (120 mm), y is width (240 mm), z is up."""
    grey, white = mat("body grey", (0.10, 0.12, 0.13)), mat("shell white", (0.74, 0.76, 0.74), 0.5)
    black, glass = mat("black", (0.012, 0.012, 0.014), 0.35), mat("mirror window", (0.015, 0.022, 0.05), 0.05, 0.3)
    steel, panel = mat("steel", (0.55, 0.56, 0.57), 0.3, 0.9), mat("panel grey", (0.36, 0.39, 0.40))
    red, yellow = mat("display red", (0.85, 0.02, 0.05), 0.4, 0, 0.6), mat("warning yellow", (0.95, 0.72, 0.0))
    # fork body with its open middle; the saddle below the mirror slopes down to both faces
    body = box("fork", (-60, 60), (-70.6, 70.6), (23, 210), grey, 5)
    cut(body, box("gap", (-80, 80), (-31, 32), (111, 260), grey),
        prism("slope front", [(9, 112), (80, 12), (80, 112)], "y", -31, 32, grey),
        prism("slope back", [(-9, 112), (-80, 12), (-80, 112)], "y", -31, 32, grey),
        prism("camera ramp", [(47, 131), (61, 131), (61, 78), (58, 78)], "y", -66, -35, grey))
    for s in (-1, 1):
        # white end caps: vertical edges and top edge are chamfered toward the end face
        y0, y1, y2 = s * 70.9, s * 102, s * 120
        cap = prism("cap", [(-60, y0), (60, y0), (60, y1), (45, y2), (-45, y2), (-60, y1)], "z", 23, 210, white, 4)
        tool = prism("top chamfer", [(y1, 211), (s * 130, 211), (s * 130, 186), (y2, 196)], "x", -70, 70, white)
        slots = []
        for face in (-1, 1):
            for i in range(13):
                z = 150 - 6.85 * i
                slots.append(box("slot", tuple(sorted((face * 58.2, face * 63))), tuple(sorted((s * 87.5, s * 101))), (z - 0.6, z + 0.6), white))
            slots.append(box("recess", tuple(sorted((face * 55, face * 63))), tuple(sorted((s * 87.5, s * 112))), (53, 61), white))
        cut(cap, tool, *slots)
        for face in (-1, 1):       # dark backing that makes slots and recesses read as openings
            box("slot back", tuple(sorted((face * 57.0, face * 58.4))), tuple(sorted((s * 88, s * 100.5))), (67, 151), black)
            # tracking (visual inertial) camera on the chamfered corner
            c = cyl("vis camera", "x", (0, 0), 6.0, 0, 5, black, 32, 0.8)
            c.data.transform(__import__("mathutils").Matrix.Translation((face * 51.5, s * 109.5, 168))
                             @ __import__("mathutils").Matrix.Rotation(math.atan2(s * 15, face * 18), 4, "Z"))
            l = cyl("vis lens", "x", (0, 0), 3.4, 5, 5.5, glass, 24)
            l.data.transform(__import__("mathutils").Matrix.Translation((face * 51.5, s * 109.5, 168))
                             @ __import__("mathutils").Matrix.Rotation(math.atan2(s * 15, face * 18), 4, "Z"))
        # antenna: low foot and an upright fin near the outside
        f0, f1 = (-66.5, -34) if s < 0 else (34, 66.5)
        box("antenna foot", (-20, 20), (f0, f1), (209, 216), grey, 2)
        a0 = (-66, -59) if s < 0 else (59, 66)
        prism("antenna fin", [(-19.5, 215), (19.5, 215), (18, 229.9), (-18, 229.9)], "y", a0[0], a0[1], grey, 2)
        # dark ring where the mirror drum meets the fork
        cyl("bearing ring", "y", (0, 154), 45, *( (-32.5, -27) if s < 0 else (28, 33.5)), black, 64, 1)
    # rotating mirror drum, with the round window in its inclined face
    drum = cyl("mirror drum", "y", (0, 154), 41.5, -27, 28, black, 96, 3)
    cut(drum, box("flat", (30, 60), (-40, 40), (100, 200), black))
    cyl("window ring", "x", (0.5, 154), 28.5, 28, 33, black, 64, 1.2)
    cyl("mirror window", "x", (0.5, 154), 25.8, 33, 33.6, glass, 64)
    box("status led", (-9, 9), (-17.5, 18.5), (110, 114.5), black, 1)
    box("led bar", (9, 9.4), (-12, 13), (111.5, 113), mat("led green", (0.1, 0.9, 0.3), 0.4, 0, 1.5))
    # HDR cameras on the left fork arm: level, down (in the ramp) and up
    box("hdr housing", (57, 60.8), (-61, -40), (159, 180), black, 1.5)
    cyl("hdr lens", "x", (-50.5, 169.5), 5.2, 60.8, 61.5, glass, 32)
    box("hdr lower", (44, 57), (-60.5, -40.5), (112, 127), black, 1.5)
    cyl("hdr up", "z", (30, -50.5), 6.5, 209.5, 211, black, 32)
    prism("warning", [(45, 146.5), (57, 146.5), (51, 157)], "x", 59.9, 60.3, yellow)
    prism("warning mark", [(49, 148.3), (53, 148.3), (51, 152.5)], "x", 60.2, 60.5, black)
    # control side (-y): touch screen, power button, fan grille
    prism("control panel", [(-40, 40), (-32, 27), (32, 27), (40, 40), (40, 182), (32, 194), (-32, 194), (-40, 182)], "y", -121, -117, panel, 1.2)
    box("touch screen", (-29, 29), (-121.6, -120), (92, 188), black, 0.5)
    box("screen image", (-25.5, 25.5), (-121.8, -121.5), (97, 178), mat("display white", (0.9, 0.9, 0.9), 0.4, 0, 0.5))
    cyl("start button", "y", (0, 138), 12.5, -122.0, -121.7, red, 48)
    cyl("power button", "y", (25, 79.5), 4.2, -121.8, -120, black, 24, 0.6)
    for i in range(10):
        box("grille", (-27, 12.5), (-121.5, -120), (38 + 4.05 * i, 40 + 4.05 * i), black)
    # battery side (+y): lid with its parting line, and the red brand stripe
    prism("battery lid", [(-40, 28), (40, 28), (40, 98), (-40, 110)], "y", 118, 121, white, 1.2)
    prism("upper cover", [(-40, 112), (40, 100), (40, 182), (32, 192), (-32, 192), (-40, 182)], "y", 118, 121, white, 1.2)
    box("lid latch", (30, 44), (112, 120.5), (96, 106), white, 1)
    box("brand mark", (-9, 9), (120.9, 121.2), (150, 154), red)
    # quick-release base
    cyl("base neck", "z", (0, 0), 45, 8, 24, black, 64, 1.5)
    cyl("base flange", "z", (0, 0), 52.2, 4, 10, steel, 96, 1.5)
    cyl("base plate", "z", (0, 0), 49.5, 0, 4.5, black, 96, 0.8)
    box("release latch", (40, 50), (-13, 13), (9, 22), steel, 1.2)
    cyl("power socket", "x", (28, 16), 5.5, 33, 39, steel, 24)
    for i in range(3):
        t = 2 * math.pi * i / 3 + math.pi / 2
        cyl("screw", "z", (38 * math.cos(t), 38 * math.sin(t)), 2.4, -0.4, 0.5, steel, 16)
    for o in bpy.context.scene.objects:          # the published envelope is 240 mm over the shells
        for v in o.data.vertices:
            v.co.y = max(-120.0, min(120.0, v.co.y * 120.0 / 122.0))


def dl100():
    """SICK DL100-21AA2112: the beam leaves along +x; y is width (69.4 mm), z is height (82.5 mm)."""
    blue, black = mat("sick blue", (0.02, 0.16, 0.42), 0.45), mat("black", (0, 0, 0))
    window, steel = mat("optics window", (0.10, 0.01, 0.012), 0.08, 0.2), mat("steel", (0, 0, 0))
    label = mat("label yellow", (0.95, 0.72, 0.0))
    body = prism("housing", [(-104.5, 0), (-3.5, 0), (0, 67.3), (-2, 71), (-104.5, 71)], "y", -34.7, 34.7, blue, 1.8)
    cut(body, prism("window pocket", [(-6, 3), (2, 3), (4, 64.5), (-2.8, 64.5)], "y", -31.4, 31.4, blue))
    prism("window", [(-6, 3.2), (-4.6, 3.2), (-1.4, 64.3), (-2.8, 64.3)], "y", -31.2, 31.2, window)
    cyl("emitter", "x", (-20, 34.3), 4, -5, -2.6, black, 32)
    cyl("receiver", "x", (0, 34.3), 13, -5, -2.7, mat("receiver lens", (0.25, 0.03, 0.04), 0.05, 0.1), 48)
    prism("display hood", [(-48, 71), (-3, 71), (-12, 73.5), (-47, 80)], "y", -24, 24, black, 1.2)
    box("display", (-32, -24), (-16, 16), (76.2, 78.0), mat("display", (0.02, 0.10, 0.05), 0.2, 0, 0.4))
    for i in range(4):
        box("key", (-19, -15.5), (-13 + 7 * i, -8.5 + 7 * i), (74.3, 75.8), steel, 0.6)
    for x in (-87.6, -64.6):
        for y in (-16.5, 16.5):
            cyl("m12 socket", "z", (x, y), 7.2, 71, 81.5, steel, 32, 0.6)
            cyl("m12 insert", "z", (x, y), 5.0, 81.4, 82.5, black, 32)
    for s in (-1, 1):
        box("label", (-46, -14), tuple(sorted((s * 34.6, s * 34.95))), (10, 62), black)
        prism("laser label", [(-37, 25), (-23, 25), (-30, 37)], "y", *sorted((s * 34.9, s * 35.2)), label)
        box("side grip", (-104.6, -85), tuple(sorted((s * 33, s * 35.6))), (4, 14), steel, 0.8)
        box("side grip", (-104.6, -85), tuple(sorted((s * 33, s * 35.6))), (55, 66), steel, 0.8)
    box("alignment bracket", (-119.9, -104), (-28, 28), (50, 57), steel, 1)
    box("bracket web", (-110, -104), (-28, 28), (8, 60), steel, 1)
    for z in (14, 57):
        for y in (-18, 18):
            cyl("alignment screw", "x", (y, z), 3.2, -116, -104, steel, 20)


if __name__ == "__main__":
    out = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "web/static/models"
    for o in list(bpy.context.scene.objects):
        bpy.data.objects.remove(o, do_unlink=True)
    mat("steel", (0.55, 0.56, 0.57), 0.3, 0.9), mat("black", (0.012, 0.012, 0.014), 0.35)
    rtc360()
    export(os.path.abspath(os.path.join(out, "leica_rtc360.glb")))
    dl100()
    export(os.path.abspath(os.path.join(out, "sick_dl100.glb")))
