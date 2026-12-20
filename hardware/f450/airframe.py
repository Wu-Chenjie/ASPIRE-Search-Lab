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
    ExportDXF,
    ExportSVG,
    Face,
    Location,
    Plane,
    Pos,
    Rot,
    Solid,
    Vector,
    Wire,
    export_step,
    export_stl,
    import_step,
)

# Reference dimensions. Positions refer to underside of the distribution board.
MOTOR_RADIUS = 225
PROP_R = 120
GUARD_R = 132
PITCH = 127
LIDAR_BASE = 122
CAMERA = (109, 0, -25)
DOWN = 15
PACK = (136, 42, 29.5)
PACK_X = 0
SKID_LENGTH, SKID_WIDTH, SKID_HEIGHT = 330, 265, 190
ARCH_X, BOLT_Y = 77, 18
TUBE_Y, TUBE_R = 34, 4
SHIM = 4
BELLY_OFFSET = Pos(0, 0, 2 - SHIM)
NANO_HOLES = [(x, y) for x in (-23, 35) for y in (-40, 46)]
GROUND = -2 - SKID_HEIGHT
ROOT_TOP = (42, 58)
ROOT_BASE = 58
ARMS = [(1, -45, 1, 22), (2, 135, 1, 57), (3, 45, -1, -24), (4, -135, -1, -63)]
COLORS = dict(
    red="d62836",
    ivory="edece6",
    carbon="25282d",
    polymer="146578",
    clamp="f49236",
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
def button(d, length):
    # The bore represents the major diameter. No helical thread.
    return socket(0.93 * d).fuse(cyl((0, 0, -length), d / 2, length))


def bolt(x, y, z, d, length, upward=False):
    add(
        f"M{d}x{length}",
        "steel",
        button(d, length).moved(Pos(x, y, z) * Rot(180 if upward else 0, 0, 0)),
    )


@lru_cache(None)
def mould():
    body = poly(
        [
            (37, -16),
            (84, -18),
            (194, -10.8),
            (226, -15),
            (226, 15),
            (194, 10.8),
            (84, 18),
            (37, 16),
        ],
        20,
        12,
    )
    body = body.fuse(cyl((225, 0, 20), 15.5, 12))
    tools = [block((50, 0, 26), (34, 13, 16), 4)]
    for a in range(82, 200, 24):
        b, w = a + 24, 15.1 - (a - 82) * 0.056
        for i in SIGNS:
            tools.append(
                poly([(a + 2, i * w), (b - 2, i * (w - 1)), (a + 12, i * 1.7)], 18, 17)
            )
        tools.append(poly([(a + 1, -w + 2), (a + 1, w - 2), (a + 10, 0)], 18, 17))
        tools.append(poly([(b - 1, -w + 3), (b - 1, w - 3), (b - 10, 0)], 18, 17))
    for x, y in [(0, 8), (0, -8), (9.5, 0), (-9.5, 0), (0, 0)]:
        tools.append(cyl((225 + x, y, 19), 1.75 if x or y else 4, 15))
    for x in ROOT_TOP:
        for s in SIGNS:
            tools.append(cyl((x, 11.5 * s, 26), 2.45, 7))
    tools.append(block((208, 0, 26), (4.8, 14.6, 16), 2.25))
    tools.append(block((231, 0, 24), (43.5, 36, 10)))
    web = body.cut(*tools)
    return web.fillet(0.45, web.edges().filter_by(Axis.Z))


def arm(index, angle):
    loc = Rot(0, 0, angle)
    select(f"02 Arm M{index}", loc)
    color = "red" if abs(angle) < 90 else "ivory"
    add("F450 truss", color, mould())
    mark(
        f"M{index}", (72, 0, 32.1), 5, (0, 0, 90), "ivory" if color == "red" else "gun"
    )
    for s in SIGNS:
        y = 11 * s
        add(
            "Root boss",
            color,
            cyl((ROOT_BASE, y, 2), 4.7, 18).cut(cyl((ROOT_BASE, y, 2), 2.45, 6)),
        )
        add(
            "Flared web",
            color,
            Solid.extrude(
                Face(
                    Wire.make_polygon(
                        [
                            (ROOT_BASE + 4, y - 1.5, 3),
                            (ROOT_BASE + 4, y - 1.5, 20),
                            (89, y - 1.5, 20),
                            (73, y - 1.5, 16),
                            (65, y - 1.5, 10),
                        ]
                    )
                ),
                (0, 3, 0),
            ),
        )
        add("Bottom insert", "brass", ring((ROOT_BASE, y, 2), 2.45, 1.26, 6))
        for x in ROOT_TOP:
            add("Top insert", "brass", ring((x, 11.5 * s, 26), 2.45, 1.26, 6))
    for y in (-9, 9):
        beam("Landing spur", color, (191, y, 20), (201, y, -8), 3, 3.8)
        beam("Landing spur", color, (204, y, 20), (201, y, -8), 3, 3.8)
    box("Toe", color, (201, 0, -8), (7, 21, 4), 1.4, True)
    select(f"22 Arm fasteners M{index}", loc)
    for s in SIGNS:
        bolt(ROOT_BASE, 11 * s, 0, 2.5, 6, True)
        for x in ROOT_TOP:
            bolt(x, 11.5 * s, 36, 2.5, 8)
    select(f"03 ESC M{index}", loc)
    box("Heat shrink", "rubber", (143, 0, 14), (53, 23, 11.8), 2.8, True)
    box("FET plate", "alu", (143, 0, 8.1), (34, 19, 0.7), 1.2)
    box("ESC print", "carbon", (143, 0, 7.65), (32, 17, 0.3), 1)
    mark("30A", (143, 0, 7.42), 8, (180, 0, 0))
    mark(f"BRUSHLESS    M{index}", (143, 5.6, 7.42), 1.85, (180, 0, 0))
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
                (213, y, 35),
            ],
        )
    for s, c in [(-1, "plus"), (1, "ink")]:
        cable(
            "Bus " + c,
            c,
            1.3,
            [
                (117, 4 * s, 13),
                (99, 4 * s, 13),
                (83, 4 * s, 6),
                (57, 3 * s, 6),
                (41, 3 * s, 4),
            ],
        )
        pin("Pad", "gold", (41, 3 * s, 2), 2.1, 0.3)
        pin("Solder", "alu", (41, 3 * s, 2.3), 1.9, 1.7)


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
        add("Spacer 1 mm", "steel", ring((x, y, 25), 2.8, 1.6, 1))
        bolt(x, y, 25, 3, 10, True)
    add(
        "Stator foot",
        "steel",
        cyl((0, 0, 32), 12.3, 3.4).cut(
            *[
                cyl((x, y, 32), 1.51, 3.2)
                for x, y in [(0, 8), (0, -8), (9.5, 0), (-9.5, 0)]
            ]
        ),
    )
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
    shoe = ring((0, 0, 26), 15.5, 5, 3)
    add(
        "Guard seat",
        "carbon",
        shoe.cut(
            *[
                cyl((x, y, 25), 1.7, 5)
                for x, y in [(0, 8), (0, -8), (9.5, 0), (-9.5, 0)]
            ]
        ),
    )
    for a in [-102, -51, 0, 51, 102]:
        c, s = cos(radians(a)), sin(radians(a))
        beam(
            "Radial rib", "carbon", (13 * c, 13 * s, 27.1), (125 * c, 125 * s, 36), 5, 3
        )
        beam(
            "Upturn", "carbon", (124 * c, 124 * s, 35.5), (133 * c, 133 * s, 53), 5, 3.4
        )
        beam(
            "Stiffener", "gun", (18 * c, 18 * s, 27.8), (117 * c, 117 * s, 35), 1.5, 4.3
        )
    for a in [-106, 100]:
        stripe = Solid.make_cylinder(GUARD_R + 4.1, 17, Plane((0, 0, 49.8)), 6)
        add(
            "Tip marker",
            "red" if abs(angle) < 90 else "ivory",
            stripe.cut(cyl((0, 0, 49.7), GUARD_R, 18)).moved(Rot(0, 0, a)),
        )


def root_bores(top, z):
    return [
        cyl((x, s * (11.5 if top else 11), z - 1), 1.6, 4).moved(Rot(0, 0, a))
        for _, a, _, _ in ARMS
        for x in (ROOT_TOP if top else (ROOT_BASE,))
        for s in SIGNS
    ]


def circuit_board(top):
    z = 32 if top else 0
    name = "Upper deck" if top else "PDB"
    select("20 Upper plate" if top else "21 Distribution board")
    slots = []
    if top:
        outline = [
            (53, 35),
            (35, 53),
            (-35, 53),
            (-53, 35),
            (-53, -35),
            (-35, -53),
            (35, -53),
            (53, -35),
        ]
        slots.append(cyl((0, 0, 31), 13.5, 4))
        for a in range(0, 360, 90):
            for y, w in [(22.5, 10), (38.5, 6.5)]:
                slots.append(
                    block((0, y, 33), (29, w, 5), w / 2 - 0.01).moved(Rot(0, 0, a))
                )
    else:
        outline = [
            (90, 25),
            (86, 29),
            (60, 29),
            (30, 59),
            (-30, 59),
            (-60, 29),
            (-86, 29),
            (-90, 25),
            (-90, -25),
            (-86, -29),
            (-60, -29),
            (-30, -59),
            (30, -59),
            (60, -29),
            (86, -29),
            (90, -25),
        ]
        slots.append(block((0, 0, 1), (40, 3.2, 4), 1.59))
        for s in SIGNS:
            slots.extend(
                [
                    block((0, 9 * s, 1), (28, 2.7, 4), 1.34),
                    block((46 * s, 0, 1), (11, 33, 4), 1.5),
                    block((0, 46 * s, 1), (33, 12, 4), 2.5),
                ]
            )
            for t in SIGNS:
                slots.append(block((70 * s, BOLT_Y * t, 1), (30, 4.2, 4), 2.09))
    board = poly(outline, z, 2)
    if top:
        board = board.cut(
            *[cyl((158.5 * s, 0, 31), 110, 4) for s in SIGNS],
            *[cyl((0, 158.5 * s, 31), 110, 4) for s in SIGNS],
        )
    board = board.fillet(2.5, board.edges().filter_by(Axis.Z))
    for _, a, _, _ in ARMS:
        loc = Rot(0, 0, a)
        if top:
            slots.append(block((50, 0, 33), (9.5, 18, 4), 4.74).moved(loc))
        else:
            slots.append(block((54, 0, 1), (10, 10, 4), 1).moved(loc))
            for j in range(3):
                for k in range(6):
                    add(
                        "Plated via",
                        "edge",
                        ring(
                            (39 + 1.7 * j, 1.7 * k - 4.25, -0.04), 0.59, 0.28, 0.04
                        ).moved(loc),
                    )
        for x in ROOT_TOP if top else (ROOT_BASE,):
            for s in SIGNS:
                y = s * (11.5 if top else 11)
                add(
                    "Annulus",
                    "edge",
                    ring((x, y, 34 if top else -0.04), 2.66, 1.6, 0.04).moved(loc),
                )
    # Printed margins on the outward face, preserving continuous structural FR4.
    face = board.faces().sort_by(Axis.Z)[-1 if top else 0]
    margin = face.outer_wire().offset_2d(-1.15)
    d = (0, 0, 0.04 if top else -0.04)
    add("Laminate border", "edge", Solid.extrude(Face(face.outer_wire(), [margin]), d))
    for slot in slots:
        if top or slot is slots[3]:
            rim = slot.faces().sort_by(Axis.Z)[-1].outer_wire()
            add(
                "Window plating",
                "edge",
                Solid.extrude(Face(rim.offset_2d(1), [rim]), d).moved(
                    Pos(0, 0, (34 if top else 0) - rim.center().Z)
                ),
            )
    add(name, "board", board.cut(*slots, *root_bores(top, z)))


def decks():
    circuit_board(True)
    circuit_board(False)
    select("01 Chassis")
    base = block((0, 0, 35), (110, 100, 2), 5)
    add(
        "G10 load spreader",
        "carbon",
        base.cut(
            *root_bores(True, 34),
            *[cyl((x, y, 33), 1.65, 4) for x, y in POSTS],
            *[Solid.make_cone(3.05, 1.55, 1.5, Plane((x, y, 34))) for x, y in POSTS],
            block((-55, 0, 35), (10, 44, 4), 4),
            cyl((0, 0, 33), 13, 4),
            *[block((0, 38 * s, 35), (49, 8, 5), 3.95) for s in SIGNS],
        ),
    )
    for x, y in POSTS:
        # Countersunk M3 on the overhanging corners, flush against the arm.
        seat = Solid.make_cone(3, 1.5, 1.5, Plane((x, y, 34)))
        add(
            "Flush stud M3",
            "steel",
            seat.fuse(cyl((x, y, 35.5), 1.5, 6.5)).cut(hexagon(x, y, 34, 1.12, 1)),
        )
        add(
            "Aluminium pillar",
            "anodized",
            hexagon(x, y, 36, 3.6, 36).cut(cyl((x, y, 35), 1.52, 39)),
        )
        add(
            "Aluminium pillar",
            "anodized",
            hexagon(x, y, 75, 3.6, 40).cut(cyl((x, y, 74), 1.52, 46)),
        )
        pin("M3 coupling stud", "steel", (x, y, 66.5), 1.5, 14)
    # Jetson I/O is aft. Four off-centre holes, with index cut on the nose.
    tray = block((0, 0, 73.5), (110, 104, 3), 6)
    vents = [block((x, 0, 73.5), (10, 60, 5), 4.9) for x in range(-32, 33, 16)]
    vents.extend(block((0, 40 * s, 73.5), (28, 8, 5), 3.9) for s in SIGNS)
    add(
        "Compute tray",
        "polymer",
        tray.cut(
            *vents,
            *[cyl((x, y, 71), 1.75, 5) for x, y in POSTS],
            *[cyl((x, y, 71), 1.5, 5) for x, y in NANO_HOLES],
            block((55, 0, 73.5), (6, 12, 5), 2.9),
        ),
    )

    select("07 LiDAR deck")
    # Four ribs transfer the load to the pillars. Keep the metal face against the sensor.
    plate = block((0, 0, 120.5), (124, 124, 3), 6).cut(
        *[cyl((x, y, 118), 1.7, 5) for x, y in POSTS + LIVOX_HOLES]
    )
    add("Al 6061 spreader", "anodized", plate)
    spider = block((0, 0, 117), (64, 52, 4), 7)
    for x, y in POSTS:
        sx, sy = x / 49, y / 43
        p = poly(
            [(sx * u, sy * v) for u, v in [(17, 23), (30, 12), (54, 38), (44, 48)]],
            115,
            4,
        )
        spider = spider.fuse(p, cyl((x, y, 115), 7.5, 4))
    spider = spider.cut(
        block((0, 0, 117), (34, 36, 6), 6),
        *[cyl((x, y, 114), 1.75, 6) for x, y in POSTS + LIVOX_HOLES],
    )
    add("MID spider", "polymer", spider)
    for x, y in POSTS:
        add("Post washer", "steel", ring((x, y, 122), 3.5, 1.6, 0.5))
        bolt(x, y, 122.5, 3, 12)
    for x, y in LIVOX_HOLES:
        # Integral flange. Grip = 4 printed + 3 aluminium, 3 mm in the M3 tap.
        boss = button(3, 10).fuse(cyl((0, 0, 0), 3.45, 0.5))
        add("M3x10 flanged", "steel", boss.moved(Pos(x, y, 115) * Rot(180, 0, 0)))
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
            route += [(-49, -21, 17), (-32, -28, 15), (-40, -40, 16)]
        elif i == 2:
            route += [(-54, 1, 17), (-37, 18, 16), (-30, 28, 16), (-42, 42, 17)]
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
    for x, y in NANO_HOLES:
        add("5 mm spacer", "ivory", ring((x, y, 75), 2.5, 1.4, 5))
        add("Insulating washer", "ivory", ring((x, y, 81.6), 2.8, 1.4, 0.5))
        bolt(x, y, 82.1, 2.5, 16)
        add("M2.5 washer", "steel", ring((x, y, 71.5), 3, 1.35, 0.5))
        add(
            "M2.5 locknut",
            "steel",
            hexagon(x, y, 68, 2.89, 3.5).cut(cyl((x, y, 67), 1.26, 5)),
        )
    pcb = block((-0.5, 0, 80.8), (79, 100, 1.6), 3)
    add("B01", "green", pcb.cut(*[cyl((x, y, 79), 1.375, 4) for x, y in NANO_HOLES]))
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
    box("HDMI DP", "steel", (-34, -33, 90), (15.4, 16, 16.8), 0.6, True)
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
        beam("Clip", "carbon", (x, 49, 71.12), (x, 55, 69), 4, 1.85)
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
            (88, 36, -16),
            (92, 32, -21),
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
    select("12 D435i", BELLY_OFFSET)
    for i in SIGNS:
        y = 22.5 * i
        add(
            "Tilt bracket",
            "anodized",
            block((94.5, y, -4.55), (8, 9, 5.1), 1).cut(cyl((94.5, y, -6.6), 1.51, 5)),
        )
        bolt(94.5, y, 2, 3, 8)
        beam("Tilt flange", "anodized", (94.5, y, -6.6), (97.7, y, -11), 8, 3)


def arch(x):
    # The opening below the slotted top flange provides side access to the nuts.
    rail_z = GROUND + 9
    foot = SKID_WIDTH / 2 - 9
    shape = block((x, 0, -13), (12, 96, 22), 1.4).cut(block((x, 0, -13), (16, 82, 14)))
    for s in SIGNS:

        def point(y, z):
            return Vector(x - 6, s * y, z)

        a, b, c, d = (
            point(45, -2),
            point(89, -47),
            point(foot + 3, rail_z),
            point(foot - 3, rail_z),
        )
        e, f = point(45, -24), point(45, -10)
        outer = Edge.make_bezier(b, point(112, -77), point(foot + 10, -140), c)
        inner = Edge.make_bezier(d, point(foot + 2, -101), point(87, -35), e)
        loop = Wire(
            [
                Edge.make_line(a, b),
                outer,
                Edge.make_line(c, d),
                inner,
                Edge.make_line(e, f),
                Edge.make_line(f, a),
            ]
        )
        leg = Solid.extrude(Face(loop), (12, 0, 0))
        p, q, r = point(49, -12.5), point(77, -38), point(49, -20.2)
        window = Wire(
            [
                Edge.make_line(p, q),
                Edge.make_bezier(q, point(65, -28), point(56, -23), r),
                Edge.make_line(r, p),
            ]
        )
        leg = leg.cut(Solid.extrude(Face(window), (12, 0, 0)))
        shape = shape.fuse(
            leg,
            cyl((x - 7, foot * s, rail_z), 6.5, 14, (1, 0, 0)),
            cyl((x - 7, TUBE_Y * s, -27), 6.8, 14, (1, 0, 0)),
        )
        shape = shape.cut(
            block((x, BOLT_Y * s, -4), (4.4, 22, 6), 2.19),
            cyl((x - 8, foot * s, rail_z), 3.1, 16, (1, 0, 0)),
            cyl((x - 8, TUBE_Y * s, -27), TUBE_R + 0.1, 16, (1, 0, 0)),
        )
    return shape


def gear():
    select("13 Skids", BELLY_OFFSET)
    r = SKID_LENGTH / 2
    for i in SIGNS:
        add("Slotted bow", "carbon", arch(i * ARCH_X))
        y, z = i * (SKID_WIDTH / 2 - 9), GROUND + 9
        axis = (1, 0, 0)
        add("Skid tube", "carbon", ring((-r, y, z), 3, 2, 2 * r, axis))
        add(
            "Payload tube",
            "carbon",
            ring((-123, i * TUBE_Y, -27), TUBE_R, TUBE_R - 1, 211, axis),
        )
        for a in [-123, 86]:
            pin("End bung", "rubber", (a, i * TUBE_Y, -27), TUBE_R - 1, 2, axis)
        for s in SIGNS:
            start = s * (r - 37) - 22
            for u, v, m in [
                (0, 2, "yellow"),
                (2, 11, "rubber"),
                (11, 12.5, "yellow"),
                (12.5, 31.5, "rubber"),
                (31.5, 33, "yellow"),
                (33, 42, "rubber"),
                (42, 44, "yellow"),
            ]:
                add(
                    "Shock sleeve",
                    m,
                    ring(
                        (start + u, y, z), 9 if m == "rubber" else 8.7, 3, v - u, axis
                    ),
                )

    select("23 Saddle plates")
    # The shared isolator carries the pack and the nose bracket without extra PCB holes.
    outline = [
        (-85, -27),
        (-68, -27),
        (-61, -21),
        (61, -21),
        (68, -27),
        (100, -27),
        (100, 27),
        (68, 27),
        (61, 21),
        (-61, 21),
        (-68, 27),
        (-85, 27),
    ]
    tray = poly(outline, -SHIM, SHIM)
    tray = tray.fillet(2, tray.edges().filter_by(Axis.Z))
    tray = tray.cut(
        *[cyl((94.5, i * 22.5, -5), 1.75, 6) for i in SIGNS],
        *[block((i * 35, 0, 0), (15, 46, 2.8)) for i in SIGNS],
        *[block((x, 0, -2), (w, 27, 6), 5) for x, w in [(-54, 15), (0, 40), (54, 15)]],
    )
    for i in SIGNS:
        x = i * ARCH_X
        bores = [cyl((x, s * BOLT_Y, -13), 1.75, 20) for s in SIGNS]
        tray = tray.cut(*bores)
        add(
            "Lower bridge", "clamp", block((x, 0, -9.5), (11.5, 52, 3), 1.5).cut(*bores)
        )
        for s in SIGNS:
            y = s * BOLT_Y
            cap = block((i * 70, y, 3.5), (34, 10, 3), 1.5)
            # Split the 3.6 wide locating tongue around the M3 hole. No thin annular wall.
            for a, b in [(55.5, ARCH_X - 3.2), (ARCH_X + 3.2, 84.5)]:
                cap = cap.fuse(
                    block((i * (a + b) / 2, y, 1.3), (b - a, 3.6, 1.4), 1.79)
                )
            add("Keyed strip", "clamp", cap.cut(*bores))
    add("Pack cradle", "polymer", tray)

    select("24 Skid fasteners")
    for i in SIGNS:
        for s in SIGNS:
            x, y = i * ARCH_X, s * BOLT_Y
            bolt(x, y, 5.5, 3, 22)
            for z in [5, -11.5]:
                add("M3 flat washer", "alu", ring((x, y, z), 3.5, 1.6, 0.5))
            add(
                "M3 locknut",
                "steel",
                hexagon(x, y, -14.5, 3.175, 3).cut(cyl((x, y, -15), 1.53, 4)),
            )
            add("Nylon collar", "blue", ring((x, y, -15.5), 2.7, 1.51, 1))


def battery():
    select("14 Battery", BELLY_OFFSET)
    box("Anti-slip", "rubber", (PACK_X, 0, -2.5), (126, 40, 1), 4)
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
        outer = block((x, 0, -16.35), (13, 46, 36.5), 0.9, True)
        inner = block((x, 0, -15.9), (16, 43, 33.3))
        add("Hook loop strap", "rubber", outer.cut(inner))
        box("Buckle", "gun", (x, -24, -12), (16, 3, 7), 0.9, True)
    select("15 Power")
    # Current and voltage sensed before the distribution board.
    box("XT60", "yellow", (-102, -14, -5), (24, 16, 9), 1.8, True)
    box("XT60 split", "orange", (-102, -14, -5), (1.5, 16.2, 9.2), 0.65, True)
    box("Hall PM", "green", (-33, 0, 6), (34, 19, 8), 1.4)
    box("Shunt", "steel", (-35, 0, 11), (11, 10, 2), 0.4)
    for x, y, w, label in [
        (14, 1, 33, "5V   NANO"),
        (41, 11, 22, "12V"),
        (41, -12, 22, "5V"),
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
                (-67, 6 * j, -17.6),
                (-101, 6 * j, -17.6),
                (-120, 7 * j - 9, -15),
                (-122, 4 * j - 14, -5),
                (-114, 4 * j - 14, -5),
            ],
        )
        cable(
            "PM in",
            mat,
            1.8,
            [
                (-90, 4 * j - 14, -5),
                (-86.7, 4 * j - 14, -5),
                (-87, 4 * j - 30, -10),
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
                (-71, 25 + 1.5 * j, 12),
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
                (-83 - j * 2, -26 + j * 2, 9),
                (-52, -25 + j * 2, 9),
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
    select("16 Harness", BELLY_OFFSET)
    for i in range(5):
        cable(
            "Balance",
            "ink" if i < 4 else "plus",
            0.56,
            [
                (-67, 10 + i * 1.55, -16),
                (-91 + i * 1.6, 10 + i * 1.55, -16),
                (-91 + i * 1.6, 31 - i * 1.55, -16),
                (-71, 31 - i * 1.55, -16),
            ],
        )
    box("JST-XH cap", "ivory", (-65.5, 28, -16), (11, 12, 6), 0.6)


def optical():
    select("17 Belly", BELLY_OFFSET)
    for x in (-28, 28):
        for y in (-TUBE_Y, TUBE_Y):
            saddle = block((x, y, -31.5), (11, 12, 23), 2).cut(
                cyl((x - 6, y, -27), TUBE_R + 0.05, 12, (1, 0, 0)),
                cyl((x, y, -44), 1.55, 10),
                block((x, y, -21), (12, 3, 10)),
            )
            add("Payload clip", "anodized", saddle)
            bolt(x, y, -45, 3, 8, True)
    add(
        "Belly shelf",
        "carbon",
        block((0, 0, -44), (68, 82, 2), 5).cut(
            *[cyl((x, y, -46), 1.65, 4) for x in [-28, 28] for y in [-TUBE_Y, TUBE_Y]]
        ),
    )
    for x in [-24, 24]:
        box("Stripe", "orange", (x, 3, -45.08), (1.5, 40, 0.12))
    select("18 ANO V4", BELLY_OFFSET)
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
    select("19 TFmini-S", BELLY_OFFSET)
    box("Mount", "dark", (0, -24, -47.25), (42, 14.9, 4.5), 3)
    box("TOF", "dark", (0, -24, -53.15), (33, 15, 7.3), 1.6, True)
    for i in SIGNS:
        screw(18 * i, -24, -49.5, 1.9, (180, 0, 0))
        add("Lens hood", "ink", ring((5.5 * i, -24, -61), 5.2, 4.45, 4.25))
        pin("Lens", "glass", (5.5 * i, -24, -60.25), 4.45, 3.5)
        pin("Optical coating", "sky", (5.5 * i + 0.8, -24.6, -60.32), 0.72, 0.08)
        for j in SIGNS:
            screw(i * 13, -24 + j * 4.8, -56.8, 0.95, (180, 0, 0), "gun")
    select("16 Harness", BELLY_OFFSET)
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
            (41, 43, -47),
            (22, 47, -46),
            (-41, 47, -40),
            (-60, 45, -38),
            (-92, 45, -37),
            (-96, 40, -10),
            (-90, 34, 5),
            (-85, 9, 32),
            (-85, 9, 49),
        ],
    )
    cable(
        "ANO 5V",
        "plus",
        1.04,
        [
            (52, -16, 9),
            (63, -27, 10),
            (64, -38, 6),
            (64, -43, -20),
            (59, -43, -40),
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


def outlines(out):
    # Planar sections use the installed XY datum. The recessed face is up.
    printing = out / "Print"
    printing.mkdir(exist_ok=True)
    for key, label, filename, count in [
        ("20 Upper plate", "Upper deck", "Upper", 0),
        ("21 Distribution board", "PDB", "PDB", 0),
        ("01 Chassis", "G10 load spreader", "Spreader", 0),
        ("07 LiDAR deck", "Al 6061 spreader", "Aluminium", 0),
        ("07 LiDAR deck", "MID spider", "A-MID", 1),
        ("01 Chassis", "Compute tray", "B-Nano", 1),
        ("23 Saddle plates", "Pack cradle", "C-Pack", 1),
        ("23 Saddle plates", "Keyed strip", "D-Key", 4),
        ("23 Saddle plates", "Lower bridge", "E-Bridge", 2),
    ]:
        obj = next(s for name, m, s in parts[key] if name == label)
        faces = obj.faces().filter_by(Axis.Z).sort_by(Axis.Z)
        profile = faces[-1 if filename in ("D-Key", "Spreader") else 0]
        profile = profile.moved(Pos(0, 0, -profile.center().Z))
        dxf = ExportDXF()
        dxf.add_layer("PROFILE").add_shape(profile, layer="PROFILE")
        if filename == "C-Pack":
            dxf.add_layer("RECESS_1.4_TOP", color=1)
            for x in [-35, 35]:
                dxf.add_shape(
                    Wire.make_rect(15, 42, Plane((x, 0, 0))), layer="RECESS_1.4_TOP"
                )
        if filename == "D-Key":
            dxf.add_layer("BOSS_1.4_UNDER", color=1)
            for f in faces[:2]:
                dxf.add_shape(
                    f.outer_wire().moved(Pos(0, 0, -f.center().Z)),
                    layer="BOSS_1.4_UNDER",
                )
        if filename == "Spreader":
            dxf.add_layer("CSK_6.1_UNDER", color=1)
            for x, y in POSTS:
                dxf.add_shape(
                    Wire.make_circle(3.05, Plane((x, y, 0))), layer="CSK_6.1_UNDER"
                )
        dxf.write(out / (filename + ".dxf"))
        svg = ExportSVG(line_weight=0.22, line_color="#203448", fit_to_stroke=False)
        svg.add_shape(profile)
        svg.write(out / (filename + ".svg"))
        if count:
            flat = obj.mirror(Plane.XY) if filename == "D-Key" else obj
            flat = flat.moved(Pos(*(-flat.bounding_box().min)))
            stem = printing / f"{filename}_x{count}"
            export_stl(flat, stem.with_suffix(".stl"))
            export_step(flat, stem.with_suffix(".step"))
            print(filename, count, flat.bounding_box().size, round(obj.volume, 1))
    sample = block((0, 0, 2), (16, 54, 4), 2).cut(
        *[cyl((0, s * BOLT_Y, -1), 1.75, 6) for s in SIGNS]
    )
    export_stl(sample.moved(Pos(8, 27, 0)), printing / "00-FitOnly_x1.stl")


def export(out):
    out.mkdir(parents=True, exist_ok=True)
    outlines(out)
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
    mounts = [g for g in groups if g.label[:2] in {"13", "20", "21", "23", "24"}]
    export_step(
        Compound(children=mounts, label="F450 mounting study"), out / "F450-mounts.step"
    )


if __name__ == "__main__":
    build(sys.argv[1])
    export(Path(sys.argv[2]))
