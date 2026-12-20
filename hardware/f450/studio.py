"""Build the Blender model and inspection views from the CAD tessellation."""

from pathlib import Path
from math import radians
import sys
import json
import bpy
import bmesh
from mathutils import Vector, Euler

data, out = map(Path, sys.argv[1:3])
out.mkdir(exist_ok=True, parents=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.context.preferences.filepaths.save_version = 0
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"
scene.unit_settings.length_unit = "MILLIMETERS"
scene.render.engine = "CYCLES"
scene.cycles.samples = 16
scene.cycles.max_bounces = 5
scene.cycles.use_denoising = True
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "AgX - Medium High Contrast"
scene.world = bpy.data.worlds.new("Studio")
scene.world.color = (0.41, 0.46, 0.54)
palette, model, decals = json.loads((data / "assembly.json").read_text())


def linear(c):
    return ((c / 255 + 0.055) / 1.055) ** 2.4 if c > 10 else c / 3294.6


def material(k, h, metal, rough):
    mat = bpy.data.materials.new(k)
    col = tuple(linear(int(h[i : i + 2], 16)) for i in [0, 2, 4]) + (1.0,)
    mat.diffuse_color = col
    mat.use_nodes = True
    p = mat.node_tree.nodes.get("Principled BSDF").inputs
    p["Base Color"].default_value = col
    p["Metallic"].default_value = metal
    p["Roughness"].default_value = rough
    if k == "glass":
        p["Coat Weight"].default_value = 0.7
        p["Coat Roughness"].default_value = 0.08
    return mat


mats = {}
for k, h in palette.items():
    metal = k in ["alu", "anodized", "brass", "enamel", "gold", "steel", "gun"]
    rough = {
        "glass": 0.115,
        "rubber": 0.65,
        "carbon": 0.42,
        "prop": 0.39,
        "lithium": 0.27,
    }.get(k, 0.28 if metal else 0.36)
    mats[k] = material(k, h, 0.74 if metal else 0.04, rough)

groups = {}


def link(g, n, data, mat):
    if g not in groups:
        coll = bpy.data.collections.new(g)
        scene.collection.children.link(coll)
        pivot = bpy.data.objects.new(g, None)
        pivot.empty_display_size = 0.007
        coll.objects.link(pivot)
        groups[g] = (coll, pivot)
    obj = bpy.data.objects.new(n, data)
    groups[g][0].objects.link(obj)
    obj.parent = groups[g][1]
    data.materials.append(mats[mat])
    return obj


for g, n, m, vs, fs in model:
    mesh = bpy.data.meshes.new(n)
    mesh.from_pydata(vs, [], fs)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=0.0002)
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    mesh.shade_smooth()
    mesh.set_sharp_from_angle(angle=radians(35))
    ob = link(g, n, mesh, m)
    center = sum((Vector(v) for v in ob.bound_box), Vector()) / 8
    for v in mesh.vertices:
        v.co = (v.co - center) * 0.001
    ob.location = center * 0.001
    if (
        len(mesh.polygons) < 800
        and len(mesh.polygons) > 0
        and m not in ("glass", "signal", "plus")
    ):
        mod = ob.modifiers.new("Edge highlights", "BEVEL")
        mod.width = 0.00024 if m in ("carbon", "anodized", "gun") else 0.000125
        mod.segments = 2
        mod.harden_normals = True
        mod.angle_limit = radians(39)
    mesh.update()
del model
for g, txt, p, angles, sz, mat in decals:
    font = bpy.data.curves.new(txt, "FONT")
    font.body = txt
    font.align_x = "CENTER"
    font.align_y = "CENTER"
    font.size = sz * 0.00118
    font.extrude = 0.000025
    ob = link(g, txt, font, mat)
    ob.location = Vector(p) * 0.001
    ob.rotation_euler = Euler(tuple(map(radians, angles)), "ZYX")
bpy.ops.object.select_all(action="DESELECT")
for obj in scene.objects:
    if obj.type == "FONT":
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
bpy.ops.object.convert(target="MESH")
bpy.ops.object.select_all(action="DESELECT")
bpy.context.view_layer.update()
print("GEOMETRY READY", flush=True)
if "publish" in sys.argv:
    bpy.ops.export_scene.gltf(
        filepath=str(out / "ASPIRE-F450.glb"),
        export_format="GLB",
        export_apply=False,
        export_yup=True,
        export_animations=False,
    )
studio = bpy.data.collections.new("Studio")
scene.collection.children.link(studio)


def aim(obj, eye, center):
    obj.location = Vector(eye)
    obj.rotation_euler = (
        (Vector(center) - obj.location).to_track_quat("-Z", "Y").to_euler()
    )


def softbox(name, eye, watts, w, h):
    light = bpy.data.lights.new(name, "AREA")
    light.energy = watts
    light.shape = "RECTANGLE"
    light.size = w
    light.size_y = h
    ob = bpy.data.objects.new(name, light)
    studio.objects.link(ob)
    aim(ob, eye, (0, 0, 0))


softbox("Key", (0.38, -0.53, 0.93), 14, 0.68, 0.65)
softbox("Strip", (-0.46, 0.44, 0.6), 28, 0.12, 0.63)
softbox("Fill", (0.58, 0.4, 0.32), 6, 0.33, 0.48)
softbox("Rim", (-0.55, -0.34, 0.18), 9, 0.12, 0.55)
softbox("Bounce", (0.32, -0.15, -0.6), 3, 0.55, 0.55)
bpy.ops.mesh.primitive_plane_add(size=200, location=(0, 0, -0.19405))
ground = bpy.context.object
ground.name = "Backdrop"
ground.data.materials.append(material("Backdrop", "cdd4dd", 0, 0.86))
studio.objects.link(ground)
scene.collection.objects.unlink(ground)
cam = bpy.data.cameras.new("Inspection")
cam.clip_start = 0.002
cam.lens = 62
camobj = bpy.data.objects.new("Inspection", cam)
studio.objects.link(camobj)
scene.camera = camobj


def view(eye, center, span, w, h):
    cam.type = "ORTHO"
    cam.ortho_scale = span
    aim(camobj, eye, center)
    scene.render.resolution_x = w
    scene.render.resolution_y = h


def render(name):
    scene.render.filepath = str(out / (name + ".png"))
    bpy.ops.render.render(write_still=True)


view((1.4, -0.76, 0.55), (0, 0, 0.02), 0.799, 2440, 1690)
if "publish" in sys.argv:
    for area in bpy.context.screen.areas:
        if area.type == "VIEW_3D":
            space = area.spaces.active
            space.clip_start = 0.0005
            space.overlay.show_overlays = False
            space.region_3d.view_distance = 1.04
            space.region_3d.view_rotation = camobj.rotation_euler.to_quaternion()
            space.shading.color_type = "MATERIAL"
            space.shading.show_cavity = True
    studio.hide_viewport = True
    bpy.ops.wm.save_as_mainfile(filepath=str(out / "ASPIRE-F450.blend"), compress=True)
    studio.hide_viewport = False
if "preview" in sys.argv:
    scene.cycles.samples = 4
    scene.render.resolution_percentage = 55
if "render" in sys.argv or "preview" in sys.argv:
    render("01-Assembly")
    view((1.1, -0.41, 0.43), (0, 0, 0.057), 0.36, 1700, 1400)
    render("02-Tower")
    ground.hide_render = True
    scene.render.film_transparent = True
    view((0.42, -0.48, -1.5), (0.01, 0, -0.04), 0.32, 1600, 1320)
    render("03-Belly")

    view((-1.18, 0.54, 0.48), (-0.033, 0, 0.065), 0.34, 1730, 1360)
    render("07-Harness")
    view((0, -0.0001, 1.4), (0, 0, 0), 0.67, 1820, 1820)
    render("04-Plan")
    view((1.3, -0.95, 1.13), (0, 0, 0.03), 0.84, 2220, 1780)
    render("05-Overview")

    def show(ids):
        for name, (coll, pivot) in groups.items():
            coll.hide_render = int(name[:2]) not in ids
            pivot.location = (0, 0, 0)
            pivot.rotation_euler = (0, 0, 0)

    show({20, 21})
    for name, (_, pivot) in groups.items():
        if name.startswith("20"):
            pivot.location.x = -0.070
        if name.startswith("21"):
            pivot.rotation_euler = (radians(180), 0, radians(90))
            pivot.location.x = 0.066
    view((0, -0.00001, 1.4), (0, 0, 0), 0.273, 1840, 1320)
    render("08-Plates")
    show({2, 3, 4, 20, 21, 22})
    view((0, 0, -1), (0, 0, 0), 0.374, 2048, 2048)
    camobj.rotation_euler = (radians(180), 0, 0)
    render("09-Underside")
    show({13, 21, 23, 24})
    view((0.95, -1.35, 0.67), (0, 0, -0.081), 0.53, 2020, 1460)
    render("10-Mount")
    view((0.48, -0.77, 0.58), (0.07, 0, -0.007), 0.137, 1760, 1220)
    render("11-Clamp")
    # Separate the fasteners from the plate stack to show the insertion order.
    for name, (coll, pivot) in groups.items():
        code = int(name[:2])
        if code == 13:
            pivot.location.z = -0.026
        if code == 23:
            for obj in pivot.children:
                if obj.name.startswith("Lower"):
                    obj.location.x += 0.032 if obj.location.x > 0 else -0.032
                obj.location.z += (
                    0.013
                    if obj.name.startswith("Keyed")
                    else -0.04
                    if obj.name.startswith("Lower")
                    else -0.013
                )
        if code == 24:
            for obj in pivot.children:
                if obj.location.z < 0 and not obj.name.startswith("M3x"):
                    obj.location.x += 0.032 if obj.location.x > 0 else -0.032
                obj.location.z += (
                    (0.039 if obj.name.startswith("M3x") else 0.025)
                    if obj.location.z > 0 or obj.name.startswith("M3x")
                    else (-0.05 if "washer" in obj.name else -0.059)
                )
    view((0.73, -1.02, 0.46), (0.085, 0, -0.021), 0.192, 1780, 1600)
    render("13-Exploded")
    for name, (coll, pivot) in groups.items():
        if int(name[:2]) in (23, 24):
            for obj in pivot.children:
                obj.hide_render = True
    show({13})
    view((1.2, -0.98, 0.87), (0, 0, -0.091), 0.545, 1920, 1490)
    render("12-Gear")
    show({1, 7, 8, 9, 10, 11, 12, 14, 15, 17, 18, 19, 20, 21, 22})
    bpy.data.objects["Compute tray"].location.z += 0.076
    for name, (coll, pivot) in groups.items():
        code = int(name[:2])
        shift = {
            7: 205,
            8: 253,
            11: 107,
            9: 20,
            14: -69,
            17: -154,
            18: -178,
            19: -178,
            12: -9,
        }
        pivot.location.z = shift.get(code, 0) * 0.001
        if code == 12:
            pivot.location.x = 0.035
    view((1.3, -1.05, 0.94), (0, 0, 0.096), 0.738, 1280, 2080)
    render("06-Layers")

    # Print inventory, seen from the top of the build plate. Each part is level.
    show({1, 7, 23})
    for name, (coll, pivot) in groups.items():
        for obj in pivot.children:
            obj.hide_render = True
    layout = {
        "MID spider": [(-63, 59, 2)],
        "Compute tray": [(63, 59, 1.5)],
        "Pack cradle": [(0, -30, 2)],
        "Keyed strip": [
            (-79, -72, 2.2),
            (-79, -91, 2.2),
            (79, -72, 2.2),
            (79, -91, 2.2),
        ],
        "Lower bridge": [(-30, -81, 1.5), (30, -81, 1.5)],
    }
    for prefix, positions in layout.items():
        items = sorted(
            (ob for ob in scene.objects if ob.name.startswith(prefix)),
            key=lambda ob: ob.name,
        )
        for obj, p in zip(items, positions, strict=True):
            obj.location = Vector(p) * 0.001
            obj.hide_render = False
            if prefix == "Keyed strip":
                obj.rotation_euler.x = radians(180)
            if prefix == "Lower bridge":
                obj.rotation_euler.z = radians(90)
    ground.location.z = -0.00002
    ground.hide_render = False
    scene.render.film_transparent = False
    view((0.14, -0.76, 1.58), (0, 0.007, 0), 0.318, 1960, 1580)
    render("14-Print")
