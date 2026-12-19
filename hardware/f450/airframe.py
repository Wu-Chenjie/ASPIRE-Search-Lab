"""F450 sensor carrier. Dimensions in mm, X forward, Y port, Z up."""

from collections import defaultdict
from functools import lru_cache
from math import atan2, cos, pi, sin, radians
import json
from pathlib import Path
import sys

from build123d import (
    Axis,
    Color,
    Compound,
    Edge,
    Face,
    Location,
    Plane,
    Pos,
    Rot,
    Solid,
    Vector,
    Wire,
    export_step,
    import_step,
)

# Reference dimensions. Positions refer to underside of the distribution board.
MOTOR_RADIUS = 225
PROP_R = 120
GUARD_R = 132
PITCH = 127
LIDAR_BASE = 122
CAMERA = (109, 0, -23)
DOWN = 15
PACK = (136, 42, 29.5)
PACK_X = -8
GROUND = -181
ARMS = [(1, -45, 1, 22), (2, 135, 1, 57), (3, 45, -1, -24), (4, -135, -1, -63)]
COLORS = dict(
    red="d62836",
    ivory="edece6",
    carbon="25282d",
    board="26292b",
    edge="c2a16b",
    alu="b9c1c9",
    steel="848f9c",
    dark="16191e",
    rubber="202126",
    ink="090c10",
    enamel="c36829",
    gold="d4a348",
    brass="b58440",
    cyan="26c5c5",
    green="086148",
    glass="13243a",
    blue="1669b3",
    snow="f9fafa",
    orange="f67522",
    yellow="ffbf1a",
    plus="de2533",
    signal="eeeae2",
    purple="8364b8",
    lime="9bd444",
    sky="4fa1ca",
    jacket="383c43",
    gun="494e55",
    lithium="ef6229",
    prop="34373c",
    anodized="475059",
)
parts = defaultdict(list)
marks = []
frame = Location()
group = ""


def select(name, loc=None):
    global frame, group
    frame = Location() if loc is None else loc
    group = name


def add(name, mat, shape):
    parts[group].append((name, mat, shape.moved(frame)))


def mark(txt, pos, size, rot=(0, 0, 0), mat="snow"):
    loc = frame * Pos(*pos) * Rot(*rot)
    marks.append([group, txt, list(loc.position), list(loc.orientation), size, mat])


@lru_cache(None)
def blank(a, b, h, r, full):
    s = Solid.make_box(a, b, h, Plane((-a / 2, -b / 2, -h / 2)))
    if r:
        s = s.fillet(r, s.edges() if full else s.edges().filter_by(Axis.Z))
    return s


def block(p, d, r=0, full=False):
    return blank(*d, r, full).moved(Pos(*p))


def box(n, m, p, d, r=0, full=False):
    add(n, m, block(p, d, r, full))


def cyl(p, r, h, axis=(0, 0, 1)):
    return Solid.make_cylinder(r, h, Plane(p, z_dir=axis))


def pin(n, m, p, r, h, axis=(0, 0, 1)):
    add(n, m, cyl(p, r, h, axis))


def ring(p, r, ri, h, axis=(0, 0, 1)):
    return cyl(p, r, h, axis).cut(cyl(p, ri, h, axis))


def poly(points, z, h):
    return Solid.extrude(
        Face(Wire.make_polygon([(x, y, z) for x, y in points])), (0, 0, h)
    )


def hexagon(x, y, z, r, h):
    return poly(
        [(x + r * cos(a * pi / 3), y + r * sin(a * pi / 3)) for a in range(6)], z, h
    )


@lru_cache(None)
def socket(r):
    head = cyl((0, 0, 0), r, r * 0.64)
    head = head.fillet(0.15 * r, head.edges().sort_by(Axis.Z)[-1:])
    return head.cut(hexagon(0, 0, 0.24 * r, 0.47 * r, r))


def screw(x, y, z, r=2.65, rot=(0, 0, 0), m="steel"):
    add("Socket head", m, socket(r).moved(Pos(x, y, z) * Rot(*rot)))


def beam(n, m, a, b, w, h):
    a, b = Vector(a), Vector(b)
    axis = (b - a).normalized()
    pl = Plane((a + b) * 0.5, x_dir=Vector(0, 0, 1).cross(axis), z_dir=axis)
    add(n, m, block((0, 0, 0), (w, h, (b - a).length)).moved(pl.location))


def rod(n, m, a, b, r):
    d = Vector(b) - Vector(a)
    pin(n, m, a, r, d.length, d.normalized())


def cable(n, m, r, pts):
    # Tangent arcs at each change of direction keep harness runs inside their corridors.
    pts = list(map(Vector, pts))
    edges = []
    start = pts[0]
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        d = min((b - a).length * 0.45, (c - b).length * 0.45, 14)
        p = b - (b - a).normalized() * d
        q = b + (c - b).normalized() * d
        edges.append(Edge.make_line(start, p))
        edges.append(Edge.make_tangent_arc(p, b - a, q))
        start = q
    edges.append(Edge.make_line(start, pts[-1]))
    profile = Wire.make_circle(r, Plane(pts[0], z_dir=pts[1] - pts[0]))
    add(n, m, Solid.sweep(profile, Wire(edges)))


SIGNS = (-1, 1)
POSTS = [(i * 49, j * 43) for i in SIGNS for j in SIGNS]
LIVOX_HOLES = [(i * 24, j * 18) for i in SIGNS for j in SIGNS]


@lru_cache(None)
def mould():
    # Injection moulded arm. Alternating through pockets leave a continuous X web.
    outer = poly(
        [
            (55, -18),
            (84, -18),
            (194, -10.8),
            (226, -15),
            (226, 15),
            (194, 10.8),
            (84, 18),
            (55, 18),
        ],
        20,
        12,
    )
    outer = outer.fuse(cyl((225, 0, 20), 15.5, 12))
    tools = []
    for a in range(82, 201, 24):
        b = a + 24
        w = 15.1 - (a - 82) * 0.056
        for i in SIGNS:
            tools.append(
                poly([(a + 2, i * w), (b - 2, i * (w - 1)), (a + 12, i * 1.7)], 18, 17)
            )
        tools.append(poly([(a + 1, -w + 2), (a + 1, w - 2), (a + 10, 0)], 18, 17))
        tools.append(poly([(b - 1, -w + 3), (b - 1, w - 3), (b - 10, 0)], 18, 17))
    for x, y in [(0, 8), (0, -8), (9.5, 0), (-9.5, 0), (0, 0)]:
        tools.append(cyl((225 + x, y, 19), 1.65 if x or y else 4, 15))
    for y in SIGNS:
        tools.append(cyl((65, 11 * y, 19), 1.65, 14))
    tools.append(block((208, 0, 26), (4.8, 14.6, 16), 2.25))
    web = outer.cut(*tools)
    web = web.fillet(0.47, web.edges().filter_by(Axis.Z))
    return web


def arm(index, angle):
    loc = Rot(0, 0, angle)
    select(f"02 Arm M{index}", loc)
    color = "red" if abs(angle) < 90 else "ivory"
    add("F450 truss", color, mould())
    mark(f"M{index}", (68, 0, 34.1), 5, (0, 0, 90), "ivory")
    for s in SIGNS:
        add("Root boss", color, ring((65, 11 * s, 2), 4.85, 1.65, 18))
        beam("Root gusset", color, (66, 11 * s, 4), (97, 12 * s, 21), 3, 4)
        screw(65, 11 * s, 34)
        screw(65, 11 * s, 0, rot=(180, 0, 0))
    for y in (-9, 9):
        beam("Landing spur", color, (191, y, 20), (201, y, -8), 3, 3.8)
        beam("Landing spur", color, (204, y, 20), (201, y, -8), 3, 3.8)
    box("Toe", color, (201, 0, -8), (7, 21, 4), 1.4, True)
    select(f"03 ESC M{index}", loc)
    box("Heat shrink", "rubber", (143, 0, 14), (53, 23, 11.8), 2.8, True)
    box("FET plate", "alu", (143, 0, 8.1), (34, 19, 0.7), 1.2)
    box("ESC print", "carbon", (143, 0, 7.65), (32, 17, 0.3), 1)
    mark(f"OPTO   M{index}", (143, 0, 7.42), 4, (180, 0, 0))
    for x in [121, 165]:
        outer = block((x, 0, 20), (3, 34.4 if x == 121 else 29, 27), 1, True)
        width = 34.4 if x == 121 else 29
        inner = block((x, 0, 20), (6, width - 2, 25))
        add("Zip tie", "dark", outer.cut(inner))
        box("Tie lock", "dark", (x, -width / 2, 14), (4, 3, 4), 0.4, True)
    for j, c in enumerate(["yellow", "ink", "plus"]):
        y = (j - 1) * 5
        cable(
            "Motor phase " + str(j + 1),
            c,
            1.05,
            [
                (169, y, 14),
                (188, y, 14),
                (198, y, 17),
                (208, y, 17),
                (208.01, y, 23),
                (208, y, 35),
                (213.6, y, 35),
            ],
        )
    for s, c in [(-1, "plus"), (1, "ink")]:
        cable(
            "Bus " + c,
            c,
            1.3,
            [(117, 4 * s, 13), (99, 4 * s, 13), (83, 4 * s, 6), (67, 2.5 * s, 4)],
        )
        pin("Pad", "gold", (67, 2.5 * s, 2), 2.1, 0.3)
        pin("Solder", "alu", (67, 2.5 * s, 2.3), 1.9, 1.7)


@lru_cache(None)
def blade(hand):
    # The aft-swept trailing edge adds 0.486 mm to the tip station radius.
    sections = []
    for x, chord, sweep, th in [
        (6, 10, 0, 4.3),
        (14, 11, -1, 3.6),
        (25, 16, -3, 2.7),
        (40, 23, -4, 2.15),
        (58, 26, -4, 1.95),
        (77, 24, -2, 1.65),
        (94, 19.8, 1, 1.35),
        (108, 15, 4, 1.05),
        (116, 10, 7, 0.9),
        (118.55, 6, 9, 0.7),
        (PROP_R - 0.486, 1.6, 10, 0.4),
    ]:
        beta = atan2(PITCH, 2 * pi * max(x, 31))

        def section(t, k):
            u = (0.5 - t) * chord
            v = th * k + chord * 0.027 * 4 * t * (1 - t)
            return (
                x,
                hand * (u * cos(beta) - v * sin(beta) - sweep),
                60 + u * sin(beta) + v * cos(beta),
            )

        foil = [
            (0, 0),
            (0.035, 0.26),
            (0.13, 0.42),
            (0.30, 0.51),
            (0.55, 0.42),
            (0.8, 0.23),
            (1, 0.04),
            (1, -0.04),
            (0.76, -0.22),
            (0.45, -0.42),
            (0.25, -0.49),
            (0.085, -0.34),
            (0.02, -0.18),
        ]
        top = Edge.make_spline([section(t, k) for t, k in foil[:7]])
        bottom = Edge.make_spline([section(t, k) for t, k in foil[7:] + [foil[0]]])
        sections.append(Wire([top, Edge.make_line(top @ 1, bottom @ 0), bottom]))
    return Solid.loft(sections)


def motor(index, angle, hand, pose):
    loc = Rot(0, 0, angle) * Pos(MOTOR_RADIUS, 0, 0)
    select(f"04 Motor M{index}", loc)
    for x, y in [(0, 8), (0, -8), (9.5, 0), (-9.5, 0)]:
        screw(x, y, 17, 2.35, (180, 0, 0))
    pin("Stator foot", "steel", (0, 0, 32), 12.3, 3.4)
    pin("Insulator", "dark", (0, 0, 35.4), 11.5, 1.5)
    add("2212 rotor bell", "alu", ring((0, 0, 36.9), 14, 12.5, 16.4))
    add("Shoulder", "steel", ring((0, 0, 53.3), 13.8, 12.5, 0.9))
    for i in range(12):
        rotor = Rot(0, 0, 30 * i)
        add(
            "Copper winding",
            "enamel",
            block((8.9, 0, 45), (6, 4.1, 15.7), 1.8, True).moved(rotor),
        )
        if i % 2 == 0:
            add(
                "Vent spoke",
                "alu",
                block((8.7, 0, 53.7), (9.3, 2.9, 2.1), 1, True).moved(rotor),
            )
    for a in range(0, 360, 90):
        add(
            "Vent index",
            "gun",
            block((13.97, 0, 50.4), (0.1, 2.4, 1.3)).moved(Rot(0, 0, a)),
        )
    pin("Bearing collar", "alu", (0, 0, 51.5), 5, 4.5)
    add("Rotor stripe", "gun", ring((0, 0, 38.1), 14.04, 14, 1.1))
    pin("Prop shaft", "steel", (0, 0, 56), 2.5, 8.75)
    select(f"05 Prop M{index}", loc * Rot(0, 0, pose - angle))
    add("9450 hub", "prop", ring((0, 0, 56), 8.4, 2.55, 8))
    for theta in (0, 180):
        add(
            "9450 CW" if hand < 0 else "9450 CCW",
            "prop",
            blade(hand).moved(Rot(0, 0, theta)),
        )
    add("Washer", "steel", ring((0, 0, 64), 5.7, 2.6, 0.75))
    cap = "alu" if hand == 1 else "ink"
    add("Locknut", cap, hexagon(0, 0, 64.75, 5.3, 3.4))
    add("Dome", cap, Solid.make_sphere(4.5, Plane((0, 0, 68.1)), angle1=0))
    select(f"06 Guard M{index}", loc)
    # Open on the fuselage side. Braces stay below the full swept disc.
    for radius, width, z, h in [
        (GUARD_R, 2.2, 51, 15),
        (GUARD_R, 4, 65, 1.7),
        (GUARD_R, 4, 50, 1.7),
    ]:
        arc = Solid.make_cylinder(radius + width, h, Plane((0, 0, z)), 214)
        arc = arc.cut(cyl((0, 0, z), radius, h))
        add("Perimeter", "carbon", arc.moved(Rot(0, 0, -107)))
    shoe = ring((0, 0, 17), 15.5, 5, 3)
    add(
        "Guard seat",
        "carbon",
        shoe.cut(
            *[
                cyl((x, y, 16), 1.7, 5)
                for x, y in [(0, 8), (0, -8), (9.5, 0), (-9.5, 0)]
            ]
        ),
    )
    for a in [-102, -51, 0, 51, 102]:
        c, s = cos(radians(a)), sin(radians(a))
        beam("Radial rib", "carbon", (13 * c, 13 * s, 18), (125 * c, 125 * s, 36), 5, 3)
        beam(
            "Upturn", "carbon", (124 * c, 124 * s, 35.5), (133 * c, 133 * s, 53), 5, 3.4
        )
        beam("Stiffener", "gun", (18 * c, 18 * s, 19), (117 * c, 117 * s, 35), 1.5, 4.3)
    for a in [-106, 100]:
        stripe = Solid.make_cylinder(GUARD_R + 4.1, 17, Plane((0, 0, 49.8)), 6)
        add(
            "Tip marker",
            "red" if abs(angle) < 90 else "ivory",
            stripe.cut(cyl((0, 0, 49.7), GUARD_R, 18)).moved(Rot(0, 0, a)),
        )


def decks():
    select("01 Chassis")
    for top, z in [(False, 0), (True, 32)]:
        outline = [
            (68, -29),
            (68, 29),
            (64, 40),
            (65, 53),
            (54, 65),
            (39, 64),
            (22, 55),
            (-22, 55),
            (-39, 64),
            (-54, 65),
            (-65, 53),
            (-64, 40),
            (-68, 29),
            (-68, -29),
            (-64, -40),
            (-65, -53),
            (-54, -65),
            (-39, -64),
            (-22, -55),
            (22, -55),
            (39, -64),
            (54, -65),
            (65, -53),
            (64, -40),
        ]
        if not top:
            outline = [
                (86, -30),
                (86, 30),
                *outline[2:12],
                (-86, 30),
                (-86, -30),
                *outline[14:],
            ]
        holes = [
            cyl((65, s * 11, z - 1), 1.7, 4).moved(Rot(0, 0, a))
            for _, a, _, _ in ARMS
            for s in SIGNS
        ]
        if top:
            holes += [cyl((x, y, z - 1), 1.6, 4) for x, y in POSTS]
            holes += [block((0, 45 * s, z + 1), (37, 6, 5), 2.9) for s in SIGNS]
            holes += [block((57 * s, 0, z + 1), (8, 44, 5), 2.9) for s in SIGNS]
        else:
            holes += [
                block((x, y, z + 1), (15, 4, 6), 1.8)
                for x in (-43, 27)
                for y in (-25, 25)
            ]
            holes += [cyl((x, y, z - 1), 1.6, 4) for x in (-28, 28) for y in (-31, 31)]
            holes += [cyl((78, s * 20, z - 1), 1.65, 4) for s in SIGNS]
        board = poly(outline, z, 2)
        board = board.fillet(3, board.edges().filter_by(Axis.Z))
        add("Upper deck" if top else "PDB", "board", board.cut(*holes))
        for a, b in zip(outline, outline[1:] + outline[:1]):
            beam(
                "FR4 edge",
                "edge",
                (*[0.978 * v for v in a], z + 2.04),
                (*[0.978 * v for v in b], z + 2.04),
                0.7,
                0.09,
            )
    for i in SIGNS:
        for j in SIGNS:
            x, y = 49 * i, 43 * j
            add("Aluminium pillar", "anodized", hexagon(x, y, 34, 3.6, 39))
            add("Aluminium pillar", "anodized", hexagon(x, y, 75, 3.6, 44))
            for z in [34, 71.8, 75, 117.8]:
                pin("Shoulder", "steel", (x, y, z), 3.8, 1.2)
    # Tray with cooling windows. Standoffs bypass the vibration-isolated FC.
    vents = [block((x, 0, 74), (6, 54, 4), 2.9) for x in range(-28, 29, 14)]
    add(
        "Compute tray",
        "carbon",
        block((0, 0, 74), (110, 101, 2), 6).cut(
            *vents, *[cyl((x, y, 72), 1.6, 4) for x, y in POSTS]
        ),
    )
    select("07 LiDAR deck")
    plate = block((0, 0, 120.5), (122, 122, 3), 10)
    add(
        "Al 6061 spreader",
        "anodized",
        plate.cut(*[cyl((x, y, 118), 1.65, 5) for x, y in POSTS + LIVOX_HOLES]),
    )
    for x, y in POSTS:
        screw(x, y, 122)
    for x, y in LIVOX_HOLES:
        screw(x, y, 119, rot=(180, 0, 0))
    mark("ASPIRE   /   450", (50, 0, 122.05), 5, (0, 0, 90))
    for s in SIGNS:
        box("Index", "orange", (50, s * 26, 122.08), (3, 8, 0.12))
        box("Rail line", "steel", (0, s * 55, 122.08), (72, 0.5, 0.12))
    mark("MID-360     /     01", (0, -50, 122.08), 3.5)
    mark("LIVOX     +X", (0, 50, 122.08), 3.5, (0, 0, 180))


def lidar(path):
    # Livox 2023-01 release has Y up, connector on +X. Place its M12 aft.
    ref = import_step(path)
    select(
        "08 MID-360", Pos(0, 0, LIDAR_BASE + 25.9171) * Rot(0, 0, 180) * Rot(90, 0, 0)
    )
    for obj, mat in zip(
        ref.children,
        ("glass", "gun", "steel", "steel", "steel", "steel", "steel", "dark"),
    ):
        add(obj.label, mat, obj)
    select("16 Harness")
    for x, r, length, mat in [
        (-34, 8.4, 13, "steel"),
        (-47, 7, 16, "rubber"),
        (-63, 5.8, 10, "jacket"),
    ]:
        pin("M12 backshell", mat, (x, 0, 136.25), r, length, (-1, 0, 0))
    for i in range(6):
        pin(
            "Strain relief",
            "rubber",
            (-63 - i * 1.75, 0, 136.25),
            6.1,
            0.75,
            (-1, 0, 0),
        )
    cable(
        "LiDAR trunk",
        "jacket",
        3.25,
        [(-73, 0, 136.25), (-92, 0, 136.25), (-106, 0, 120), (-106, 0, 99)],
    )
    box("Y junction", "dark", (-106, 0, 95), (11, 14, 16), 3, True)


def autopilot():
    select("09 Pixhawk")
    box("Isolation base", "carbon", (0, 0, 35), (97, 71, 2), 6)
    for x in (-42, 42):
        for y in (-30, 30):
            for z, r, h in [(36, 5.2, 1.2), (37.2, 4.5, 5.3), (44.5, 4.9, 1.2)]:
                pin("Damper", "cyan", (x, y, z), r, h)
    box("Floating plate", "board", (0, 0, 43.5), (97, 71, 2), 6)
    box("Adhesive", "rubber", (0, 0, 45.5), (70, 45, 2), 4)
    box("FMUv2", "dark", (0, 0, 54.25), (81.5, 50, 15.5), 3.6, True)
    box("Split line", "gun", (0, 0, 53), (81.6, 50.1, 1), 3.8)
    box("Top label", "carbon", (1, 0, 62.05), (72, 46, 0.15), 4)
    mark("PIXHAWK", (-17, 0, 62.17), 6, (0, 0, -90))
    mark("FMU  v2", (-25, 0, 62.17), 2.7, (0, 0, -90), "steel")
    add(
        "Nose arrow",
        "snow",
        poly(
            [(12, -1), (20, -1), (20, -4), (27, 0), (20, 4), (20, 1), (12, 1)],
            62.15,
            0.12,
        ),
    )
    for i, c in enumerate(["lime", "orange", "cyan"]):
        pin("LED", c, (4, 4 * (i - 1), 62.15), 1.05, 0.4)
    for s, names in [
        (1, ["GPS", "TELEM2", "TELEM1", "CAN"]),
        (-1, ["POWER", "I2C", "SER 4/5", "ADC"]),
    ]:
        for x, title in zip([-23, -8, 7, 22], names):
            box(title, "ink", (x, 18 * s, 62.3), (12, 5, 0.6), 0.55)
            box("DF13", "ivory", (x, 18 * s, 62.65), (10.8, 4.2, 0.7), 0.4)
            box("Slot", "ink", (x, 18 * s, 63), (9.6, 2.6, 0.32))
            for j in range(6):
                box(
                    "Contact",
                    "gold",
                    (x + (j - 2.5) * 1.25, 18 * s, 63.15),
                    (0.38, 1, 0.4),
                )
            mark(title, (x, 12.5 * s, 62.2), 2.2, (0, 0, 180 if s > 0 else 0))
    box("Outputs", "ink", (-41, 0, 53), (3.2, 42, 9), 1.1)
    for i in range(16):
        for j in range(3):
            box(
                "Servo pin",
                "gold",
                (-45, (i - 7.5) * 2.54, 50.46 + 2.54 * j),
                (6, 0.62, 0.62),
            )
    for i in (0, 1, 2, 3, 15):
        box("PWM plug", "rubber", (-47.5, (i - 7.5) * 2.54, 53), (10, 2.46, 8), 0.35)
    for x, y in [(-8, 18), (-23, -18)]:
        box("Harness plug", "ivory", (x, y, 64.5), (10.6, 4.2, 3.1), 0.55)
    select("10 Receiver")
    box("SBUS RX", "dark", (-69, 0, 9), (31, 23, 14), 2, True)
    box("Decal", "gun", (-69, 0, 16.03), (29, 21, 0.1), 2)
    mark("S.BUS", (-69, 0, 16.1), 4.5)
    pin("Link", "lime", (-76, 6, 16.1), 1.1, 0.5)
    for j in SIGNS:
        cable(
            "Antenna",
            "ink",
            0.68,
            [
                (-84, 5 * j, 11),
                (-97, 5 * j, 11),
                (-110, 30 * j, 14),
                (-110, 68 * j, 18),
            ],
        )
    select("16 Harness")
    cable(
        "RC IN",
        "signal",
        1.1,
        [(-52, 19, 53), (-71, 19, 53), (-75, 19, 38), (-75, 18, 22), (-68, 10, 15)],
    )
    for i, a, _, _ in ARMS:
        y = (i - 1 - 7.5) * 2.54
        sign = 1 if a > 0 else -1
        x = 74 * cos(radians(a))
        end = (116 * cos(radians(a)), 116 * sin(radians(a)), 16)
        route = [
            (-52.5, y, 55),
            (-57, y, 55),
            (
                -57 + (-2.0 if i == 4 else -0.1 if i == 2 else 1.7),
                y + 2.6,
                24 if i == 2 else 26 if i != 4 else 29,
            ),
        ]
        if i == 4:
            route += [(-60, -23, 19), (-43, -40, 17)]
        elif i == 2:
            route += [(-54, 1, 17), (-50, 22, 18), (-42, 42, 17)]
        else:
            route += [(-41, y + 1.8, 18), (18, sign * 15, 18), (40, sign * 40, 17)]
        cable(
            f"PWM+GND M{i}",
            "signal" if i % 2 else "orange",
            0.82,
            route + [(x, sign * abs(x), 17), end],
        )


def compute():
    select("11 Jetson Nano")
    for i in SIGNS:
        for j in SIGNS:
            x, y = 35 * i, 45 * j
            add("Spacer", "brass", hexagon(x, y, 75, 2.8, 5))
            screw(x, y, 81.6, 2.3)
    pcb = block((0, 0, 80.8), (80, 100, 1.6), 3)
    add(
        "B01",
        "green",
        pcb.cut(*[cyl((35 * i, 45 * j, 79), 1.6, 4) for i in SIGNS for j in SIGNS]),
    )
    box("SO-DIMM", "dark", (-19, 0, 84.8), (4, 71, 6.4), 0.5)
    box("Nano module", "green", (8, 0, 88), (50, 69.6, 1.4), 0.7)
    box("Thermal block", "gun", (8, 0, 90.1), (45, 66, 2.8), 0.6)
    for i in range(18):
        box(
            "Heat sink",
            "dark",
            (-13.25 + i * 2.5, 0, 100.25),
            (1.12, 65, 17.5),
            0.32,
            True,
        )
    for y in (-38, 38):
        for i in range(11):
            box("SMD", "steel", (-16 + i * 4, y, 82.1), (2, 1.45, 0.9), 0.12)
    box("J41", "ink", (36, 0, 85.4), (5.2, 51, 7.6))
    for i in range(20):
        for j in SIGNS:
            box(
                "GPIO", "gold", (36 + j * 1.27, 2.54 * (i - 9.5), 91.6), (0.6, 0.6, 4.8)
            )
    for y in (-41, -32):
        box("CSI", "ivory", (16, y, 84), (22, 4, 4.8), 0.6)
        box("Latch", "ink", (16, y, 86.65), (20, 2, 0.5))
    for y in (19, 2):
        box("USB-A cage", "alu", (-33, y, 89.35), (15.6, 14.5, 15.5), 0.6, True)
        for z in (85.9, 93.1):
            box("USB throat", "ink", (-40.88, y, z), (0.24, 13, 5.9))
            box("USB 3.0", "blue", (-41.03, y, z + 0.9), (0.1, 11.8, 1.8))
    box("Ethernet", "alu", (-31.5, -15, 88.5), (19.4, 16.2, 13.8), 0.6, True)
    box("Magnetics", "ink", (-41.3, -15, 88.5), (0.4, 13, 11))
    for i, col in enumerate(["lime", "yellow"]):
        box("Status", col, (-41.5, -20 + 10 * i, 94), (0.3, 2.2, 1))
    box("HDMI DP", "steel", (-32, -33, 90), (18, 16, 16.8), 0.6, True)
    for z in (86, 94):
        box("Video", "ink", (-41.2, -33, z), (0.6, 14, 5), 0.25)
    box("J25", "ink", (-33, 34, 87), (15, 9, 10.8), 0.6, True)
    box("J48", "blue", (-20, 40, 84.6), (6, 2.5, 6), 0.4)
    mark("NVIDIA   /   NANO", (6, 45, 81.67), 3.6)
    select("16 Harness")
    box("RJ45 boot", "rubber", (-54, -15, 88.5), (25, 14, 12), 1.8, True)
    for i in range(4):
        box(
            "Ethernet collar",
            "gun",
            (-68 - i * 2, -15, 88.5),
            (1.5, 10 - i * 0.7, 9 - i * 0.6),
            0.65,
            True,
        )
    cable(
        "100BASE-TX",
        "sky",
        2.35,
        [(-74, -15, 88.5), (-89, -15, 88.5), (-98, -13, 87), (-106, -4, 90)],
    )
    pin("DC inlet", "rubber", (-40.5, 34, 87), 5, 22, (-1, 0, 0))
    # The camera and two independent serial adapters occupy three USB ports.
    for y, z, what in [(19, 93.1, "D435i"), (2, 93.1, "TELEM2"), (2, 85.9, "ANO")]:
        box(what, "carbon", (-51, y, z), (21, 14, 6.8), 0.9, True)
        box("Relief", "rubber", (-64, y, z), (5, 8, 5.9), 0.8, True)
    for y, z, ident in [(-3, 64, "3V3"), (9, 61, "UART")]:
        box("USB UART " + ident, "gun", (-85, y, z), (14, 10, 28), 1.6, True)
        box("Retainer", "carbon", (-76, y, z), (4, 11, 26), 0.6)
        box("Rear hanger", "carbon", (-64.5, y, 74), (19, 11, 2), 0.6)
        mark(ident, (-92.1, y, z), 3.1, (90, 0, -90))
    cable("TELEM2 USB", "rubber", 1.85, [(-66, 2, 93.1), (-85, 2, 93.1), (-85, -3, 78)])
    cable("ANO USB", "rubber", 1.85, [(-66, 2, 85.9), (-78, 9, 85.9), (-85, 9, 75)])
    cable(
        "TELEM2 TX RX GND",
        "sky",
        1.2,
        [
            (-85, -3, 50),
            (-85, -3, 40),
            (-68, 1, 40),
            (-57, 14, 68),
            (-8, 18, 69),
            (-8, 18, 65),
        ],
    )
    for x in (-18, 18):
        add("USB guide", "rubber", ring((x - 2, 56, 66), 3.4, 2.2, 4, (1, 0, 0)))
        beam("Clip", "carbon", (x, 49, 73), (x, 55, 69), 4, 2)
    cable(
        "USB3 SS",
        "rubber",
        2.1,
        [
            (-66, 19, 93.1),
            (-78, 19, 93.1),
            (-79, 38, 98),
            (-68, 57, 91),
            (-42, 56, 66),
            (38, 56, 66),
            (74, 48, 48),
            (85, 38, 32),
            (88, 36, -14),
            (92, 32, -19),
        ],
    )


def camera():
    # Case axis along Y. Paired back taps and short right-angle USB-C.
    select("12 D435i", Pos(*CAMERA) * Rot(0, DOWN, 0))
    case = blank(25, 90, 24.15, 12.4, False).moved(Pos(-0.425, 0, 0) * Rot(0, 90, 0))
    # Round the silver shell along the viewing direction.
    case = case.fillet(1.6, case.edges().filter_by(Axis.X, reverse=True))
    add(
        "Aluminium shell",
        "alu",
        case.cut(*[cyl((-13, y, 0), 1.5, 3.5, (1, 0, 0)) for y in [-22.5, 22.5]]),
    )
    for x, h, w, t, r, m in [
        (11.68, 22, 87, 0.25, 10.9, "gun"),
        (11.84, 20, 85, 0.25, 9.95, "ink"),
    ]:
        add("Bezel", m, blank(h, w, t, r, False).moved(Pos(x, 0, 0) * Rot(0, 90, 0)))
    for y, r in [(-32.5, 5), (-11.5, 4.5), (17.5, 5), (32.5, 3.8)]:
        pin("Filter", "carbon", (11.95, y, 0), r, 0.18, (1, 0, 0))
        pin("Barrel", "gun", (12.12, y, 0), r * 0.81, 0.19, (1, 0, 0))
        pin("Optics", "glass", (12.29, y, 0), r * 0.73, 0.12, (1, 0, 0))
        pin("Pupil", "ink", (12.4, y, 0), r * 0.46, 0.12, (1, 0, 0))
        pin("Reflection", "sky", (12.48, y - 0.65, 0.94), 0.5, 0.08, (1, 0, 0))
    pin("Activity", "lime", (11.95, 25, 0), 0.74, 0.2, (1, 0, 0))
    for i in SIGNS:
        for x in (-5, -2, 1):
            for j in range(5):
                box(
                    "Cooling",
                    "gun",
                    (x, i * (9 + j * 3.9), 12.51),
                    (1.15, 2.6, 0.14),
                    0.55,
                )
        box("Rear bracket", "anodized", (-14, 22.5 * i, 0), (3, 11, 24), 0.8)
        screw(-15.5, 22.5 * i, 0, 2.55, (0, -90, 0))
    box("USB-C elbow", "ink", (-16.6, 32.3, -1), (8.2, 10, 6), 1.6, True)
    select("12 D435i")
    box("Camera shoe", "anodized", (79, 0, -1.5), (14, 55, 3), 2)
    for i in SIGNS:
        screw(78, 20 * i, 2, 2.65)
        beam("Tilt bracket", "anodized", (80, 22.5 * i, -2), (98, 22.5 * i, -9), 9, 3)


def gear():
    select("13 Skids")
    for s in SIGNS:
        y = 118 * s
        rod("Runner", "carbon", (-133, y, GROUND + 8), (133, y, GROUND + 8), 5)
        for i in SIGNS:
            x = 89 * i
            a = (40 * i, 49 * s, -7)
            b = (x, y, GROUND + 8)
            rod("Carbon strut", "carbon", a, b, 5.5)
            saddle = block((40 * i, 49 * s, -4), (20, 16, 8), 3, True)
            add(
                "Upper saddle",
                "dark",
                saddle.cut(cyl((38.184 * i, 53.74 * s, -3), 3, 4)),
            )
            for u in [-7, 7]:
                screw(40 * i + u, 49 * s, -8, 2.5, (180, 0, 0))
            d = Vector(b) - Vector(a)
            for p, v in [(a, 1), (b, -1)]:
                axis = d.normalized() * v
                pin("Ferrule", "gun", p, 7.3, 20, axis)
                pin(
                    "Collar",
                    "red" if i == 1 else "ivory",
                    Vector(p) + axis * 16,
                    7.5,
                    3,
                    axis,
                )
            rod(
                "T grip",
                "rubber",
                (x - 11, y, GROUND + 8),
                (x + 11, y, GROUND + 8),
                7.5,
            )
            add(
                "Foam sleeve",
                "rubber",
                ring((i * 101, y, GROUND + 8), 8, 5, 29, (i, 0, 0)),
            )
            pin("Cap", "gun", (i * 133, y, GROUND + 8), 5.3, 2, (i, 0, 0))
            for j in range(4):
                add(
                    "Grip",
                    "ink",
                    ring((i * (104 + j * 6), y, GROUND + 8), 8.02, 8, 1, (i, 0, 0)),
                )
        rod("Cross brace", "anodized", (-61, 79 * s, -79), (61, 79 * s, -79), 2.4)
        for i in SIGNS:
            rod(
                "Cross clamp",
                "rubber",
                (i * 59, 76 * s, -73),
                (i * 63, 82 * s, -85),
                6.6,
            )


def battery():
    select("14 Battery")
    box("Anti-slip", "rubber", (PACK_X, 0, -1.5), (126, 40, 3), 4)
    box("LiPo 4S", "lithium", (PACK_X, 0, -3 - PACK[2] / 2), PACK, 3.1, True)
    for j in SIGNS:
        box("Label", "carbon", (PACK_X, 21.07 * j, -17.75), (119, 0.24, 22), 0.1)
        mark(
            "4S    14.8 V", (PACK_X, 21.24 * j, -16), 5.6, (90, 0, 180 if j > 0 else 0)
        )
        mark(
            "LiPo    /    4000 mAh",
            (PACK_X, 21.24 * j, -23),
            3.1,
            (90, 0, 180 if j > 0 else 0),
            "orange",
        )
        box("Label flash", "yellow", (PACK_X + 48 * j, 21.24 * j, -17), (13, 0.16, 5))
        x = PACK_X + 35 * j
        outer = block((x, 0, -17.25), (13, 47, 34.5), 1, True)
        inner = block((x, 0, -15.8), (16, 43, 33.4))
        add("Hook loop strap", "rubber", outer.cut(inner))
        box("Buckle", "gun", (x, -24, -12), (16, 3, 7), 0.9, True)
    select("15 Power")
    # Current and voltage sensed before the distribution board.
    box("XT60", "yellow", (-96, -14, -5), (24, 16, 9), 1.8, True)
    box("XT60 split", "orange", (-96, -14, -5), (1.5, 16.2, 9.2), 0.65, True)
    box("Hall PM", "green", (-33, 0, 6), (34, 19, 8), 1.4)
    box("Shunt", "steel", (-35, 0, 11), (11, 10, 2), 0.4)
    for x, y, w, label in [
        (14, 1, 33, "5V   NANO"),
        (44, 11, 23, "12V"),
        (44, -12, 23, "5V"),
    ]:
        box("DC converter", "green", (x, y, 3), (w, 20, 2), 2)
        for s in SIGNS:
            pin("Feedthrough", "gold", (x - w / 2 + 2, y + 7 * s, 4), 1.6, 2.1)
        box("Thermal pad", "gun", (x + 4, y, 8), (w - 11, 17, 8), 1.1, True)
        pin("Inductor", "dark", (x - w / 2 + 5, y, 4), 4, 8)
        for u in range(5):
            box("Fin", "dark", (x + 4, y + u * 3 - 6, 13.4), (w - 12, 1.25, 2.8))
        mark(label, (x + 2, y, 14.9), 2)
    select("16 Harness")
    for j, mat in [(-1, "plus"), (1, "ink")]:
        cable(
            "Pack",
            mat,
            2,
            [
                (-75, 6 * j, -17),
                (-103, 6 * j, -17),
                (-120, 7 * j - 9, -15),
                (-122, 4 * j - 14, -5),
                (-108, 4 * j - 14, -5),
            ],
        )
        cable(
            "PM in",
            mat,
            1.8,
            [
                (-84, 4 * j - 14, -5),
                (-82, 4 * j - 14, -5),
                (-81, 4 * j - 24, -11),
                (-100, 4 * j - 30, -11),
                (-100, 4 * j - 30, 14),
                (-76, 4 * j - 23, 16),
                (-53, 4 * j - 18, 15),
                (-44 + 3 * j, 4 * j - 16, 14),
                (-44 + 3 * j, -9, 8),
            ],
        )
        cable("PM out", mat, 1.6, [(-16, 4 * j, 8), (-10.1, 4 * j, 8), (-10, 4 * j, 3)])
        pin("PDB input", "gold", (-10, 4 * j, 2), 2.8, 1)
        cable(
            "Nano 5V",
            mat,
            1.3,
            [
                (-62.5, 34 + 1.5 * j, 87),
                (-78, 38 + 1.5 * j, 87),
                (-87, 40 + 1.5 * j, 65),
                (-89, 40 + 1.5 * j, 30),
                (-73, 33 + 1.5 * j, 12),
                (-24, 18 + 1.5 * j, 11),
                (3 + 1.7 * j, 14 + 1.5 * j, 9),
                (3 + 1.7 * j, 11 + 1.5 * j, 6),
            ],
        )
        cable(
            "MID 12V",
            mat,
            1.15,
            [
                (-106, j * 2, 87),
                (-111, 2 * j, 69),
                (-106 - j * 2, -44 + j * 2, 38),
                (-90 - j * 2, -45 + j * 2, 8),
                (-83 - j * 2, -26 + j * 2, 6),
                (-52, -25 + j * 2, 6),
                (-25, -19 + j * 2, 6),
                (18, -13 + j * 2, 9),
                (27, -10 + j * 2, 16),
                (34, -4 + j * 2, 17),
                (41, -2 + j * 2, 16),
                (41, 0 + j * 2, 6),
            ],
        )
    cable(
        "POWER 6P",
        "jacket",
        1.65,
        [
            (-23, -9, 8),
            (-21, -10, 13),
            (-24, -9, 29),
            (-44, -6, 29),
            (-61, -5, 29),
            (-72, -5, 29),
            (-74, -22, 64),
            (-61, -19, 69),
            (-23, -18, 69),
            (-23, -18, 65),
        ],
    )
    for i in range(5):
        cable(
            "Balance",
            "ink" if i < 4 else "plus",
            0.56,
            [
                (-76, 10 + i * 1.55, -13),
                (-91 + i * 1.6, 10 + i * 1.55, -13),
                (-91 + i * 1.6, 31 - i * 1.55, -13),
                (-72, 31 - i * 1.55, -13),
            ],
        )
    box("JST-XH cap", "ivory", (-67, 28, -13), (11, 12, 6), 0.6)


def optical():
    select("17 Belly")
    for x in (-28, 28):
        for y in (-31, 31):
            add("Belly post", "anodized", hexagon(x, y, -43, 3.5, 43))
            screw(x, y, -45, 2.6, (180, 0, 0))
    box("Belly shelf", "carbon", (0, 0, -44), (68, 74, 2), 5)
    for x in [-24, 24]:
        box("Stripe", "orange", (x, 3, -45.08), (1.5, 40, 0.12))
    select("18 ANO V4")
    box("Foam", "rubber", (0, 6, -46.5), (18, 35, 3), 1.2)
    box("ANO FLOW", "board", (0, 6, -48.8), (22, 40, 1.6), 1)
    for w in [13, 16, 19]:
        add(
            "Silkscreen",
            "ivory",
            block((0, -1, -49.66), (w, w, 0.1), 0.35).cut(
                block((0, -1, -49.66), (w - 0.65, w - 0.65, 0.3), 0.25)
            ),
        )
    box("Flow ASIC", "ink", (0, -1, -50.2), (9, 9, 1.2), 0.7)
    for r, z, m in [(3.6, -51.6, "carbon"), (2.8, -52.4, "ink"), (1.8, -53.2, "glass")]:
        pin("Down optic", m, (0, -1, z), r, 0.81)
    mark("ANO   /   V4.0", (0, 13, -49.72), 3.1, (180, 0, 0))
    mark("FLOW", (0, 17, -49.72), 2.8, (180, 0, 0))
    box("USB", "steel", (0, 24.3, -51.15), (8.4, 5, 3), 0.8, True)
    for i in SIGNS:
        box(
            "FC" if i == 1 else "ALT",
            "ivory",
            (5.3 * i, -13, -51.7),
            (8.5, 4.5, 4.2),
            0.5,
        )
        for j in (-9, 7, 18, 23):
            box("Castellation", "gold", (10.6 * i, j, -49.73), (0.85, 2.6, 0.28), 0.2)
    pin("Status", "lime", (8, 22, -50.5), 1, 0.95)
    select("19 TFmini-S")
    box("Mount", "dark", (0, -24, -47.25), (42, 14.9, 4.5), 3)
    box("TOF", "dark", (0, -24, -53.15), (33, 15, 7.3), 1.6, True)
    for i in SIGNS:
        screw(18 * i, -24, -49.5, 1.9, (180, 0, 0))
        add("Lens hood", "ink", ring((5.5 * i, -24, -61), 5.2, 4.45, 4.25))
        pin("Lens", "glass", (5.5 * i, -24, -60.25), 4.45, 3.5)
        pin("Optical coating", "sky", (5.5 * i + 0.8, -24.6, -60.32), 0.72, 0.08)
        for j in SIGNS:
            screw(i * 13, -24 + j * 4.8, -56.8, 0.95, (180, 0, 0), "gun")
    select("16 Harness")
    cable(
        "ALT",
        "orange",
        0.94,
        [
            (-5, -14, -52),
            (-15, -14, -52),
            (-21, -16, -53),
            (-21, -24, -53),
            (-16, -24, -53),
        ],
    )
    cable(
        "ANO FC UART",
        "purple",
        1.35,
        [
            (5, -14, -52),
            (16, -14, -52),
            (23, -16, -51),
            (39, -14, -49),
            (41, 0, -41),
            (38, 39, -38),
            (-32, 39, -35),
            (-75, 36, -14),
            (-90, 32, 5),
            (-85, 9, 32),
            (-85, 9, 47),
        ],
    )
    cable(
        "ANO 5V",
        "plus",
        1.04,
        [
            (56, -16, 7),
            (66, -24, 9),
            (88, -25, 9),
            (90, -31, -15),
            (66, -33, -38),
            (40, -26, -52),
            (32, -11, -53),
            (5, -11, -53),
        ],
    )


def build(mid):
    decks()
    for index, angle, hand, pose in ARMS:
        arm(index, angle)
        motor(index, angle, hand, pose)
    autopilot()
    compute()
    camera()
    gear()
    battery()
    optical()
    lidar(mid)


def export(out):
    out.mkdir(parents=True, exist_ok=True)
    groups = []
    meshes = []
    for key, items in sorted(parts.items()):
        print(key, len(items), flush=True)
        components = []
        for n, m, shape in items:
            shape.label = n
            shape.color = Color(int(COLORS[m], 16))
            if not shape.is_valid:
                raise ValueError((key, n))
            verts, faces = shape.tessellate(0.045, 0.21)
            meshes.append((key, n, m, [[round(d, 5) for d in p] for p in verts], faces))
            components.append(shape)
        groups.append(Compound(children=components, label=key))
    with (out / "assembly.json").open("w") as fp:
        json.dump([COLORS, meshes, marks], fp, separators=(",", ":"))
    root = Compound(children=groups, label="ASPIRE F450")
    print("CAD", root.bounding_box(), len(root.solids()), "solids", flush=True)
    export_step(root, out / "ASPIRE-F450.step")


if __name__ == "__main__":
    build(sys.argv[1])
    export(Path(sys.argv[2]))
