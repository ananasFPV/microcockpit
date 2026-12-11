"""
MicroCockpit — parametric CAD model (CadQuery).

Drop-in "glass cockpit" module for 1.0-1.5 m scale RC airplanes:
cockpit tray + live instrument panel (1.9" IPS, ESP32-S3) + pilot bust with FPV camera.

World frame: X = toward the nose, Y = left (as the pilot sees it), Z = up. Units: mm.
Panel parts are modelled in a local frame (x = right, y = up, z = toward the pilot)
and placed with PANEL_TRSF.

Run:  python model.py  ->  writes out/step, out/stl, out/parts.json
"""
import json
import math
import os

import cadquery as cq
from OCP.gp import gp_Trsf

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")

# ----------------------------------------------------------------------------
# Parameters
# ----------------------------------------------------------------------------
P = dict(
    # faceplate
    fp_w=86.0, fp_bottom=-20.0, fp_side_top=15.0, fp_peak=25.0, fp_t=3.0,
    # 1.9" ST7789 170x320 IPS panel
    disp_cx=-8.0, disp_cy=-1.0, glass_w=50.8, glass_h=24.8, glass_t=1.6,
    active_w=42.7, active_h=22.7,
    win_w=43.5, win_h=23.5,
    # housing
    hs_w=58.0, hs_h=34.0, hs_d=10.6, hs_wall=1.6,
    # pcb
    pcb_w=48.0, pcb_h=26.0, pcb_t=1.0, pcb_front_z=-3.0,
    # placement
    panel_z=30.0,          # world Z of local panel origin
    pivot_local_y=-8.0, pivot_local_z=-7.5,
    pilot_x=-70.0,
    tray_x0=-104.0, tray_x1=14.0, tray_w=92.0, tray_t=2.0,
)

# local panel -> world: x_l -> -Y, y_l -> +Z, z_l -> -X  (det = +1)
PANEL_TRSF = gp_Trsf()
PANEL_TRSF.SetValues(0, 0, -1, 0,
                     -1, 0, 0, 0,
                     0, 1, 0, P["panel_z"])


def _transform(occ_shape):
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    return BRepBuilderAPI_Transform(occ_shape, PANEL_TRSF, True).Shape()


def local_to_world_pt(x, y, z):
    return (-z, -x, y + P["panel_z"])


def local_to_world_vec(x, y, z):
    return (-z, -x, y)


# ----------------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------------
def arc_center_radius():
    """Circle through (-w/2, side_top), (0, peak), (w/2, side_top)."""
    a = P["fp_w"] / 2
    s, p = P["fp_side_top"], P["fp_peak"]
    c = (a * a + s * s - p * p) / (2 * (s - p))
    return c, p - c


def box(w, h, d, center=(0, 0, 0)):
    return cq.Workplane("XY").box(w, h, d).translate(center)


def cyl(r, h, base=(0, 0, 0), axis="Z"):
    d = {"X": (1, 0, 0), "Y": (0, 1, 0), "Z": (0, 0, 1)}[axis]
    return cq.Workplane().add(cq.Solid.makeCylinder(r, h, cq.Vector(*base), cq.Vector(*d)))


# ----------------------------------------------------------------------------
# Panel (local frame)
# ----------------------------------------------------------------------------
EAR_PTS = [(-40.0, 8.0), (-40.0, -10.0), (24.0, 8.0), (24.0, -10.0)]
GAUGES = [(32.0, 8.0), (32.0, -6.0)]
GAUGE_R = 5.25
SWITCHES = [(-30.0, -16.2), (-23.0, -16.2), (-16.0, -16.2)]
KNOB = (32.0, -15.5)
ANNUN = (-8.0, 15.5)


def faceplate_outline(wp: cq.Workplane, inset=0.0):
    a = P["fp_w"] / 2 - inset
    c, r = arc_center_radius()
    r -= inset
    yb = P["fp_bottom"] + inset
    ys = c + math.sqrt(r * r - a * a)
    return (wp.moveTo(-a, yb).lineTo(a, yb).lineTo(a, ys)
            .threePointArc((0, c + r), (-a, ys)).close())


def make_faceplate():
    t = P["fp_t"]
    fp = faceplate_outline(cq.Workplane("XY")).extrude(t)
    fp = fp.edges("|Z").fillet(2.5)
    fp = fp.faces(">Z").edges().fillet(0.8)
    cx, cy = P["disp_cx"], P["disp_cy"]
    # rear pocket for the display glass
    fp = fp.cut(box(P["glass_w"] + 0.4, P["glass_h"] + 0.4, 1.8, (cx, cy, 0.9)))
    # front recess for the anti-glare window
    fp = fp.cut(box(P["win_w"] + 2.0, P["win_h"] + 2.0, 0.5, (cx, cy, t - 0.25)))
    # display window
    fp = fp.cut(box(P["win_w"], P["win_h"], t * 2, (cx, cy, t / 2)))
    # standby gauges: raised rim + recess for printed dial
    for gx, gy in GAUGES:
        fp = fp.union(cyl(GAUGE_R + 1.2, 0.7, (gx, gy, t - 0.1)))
        fp = fp.cut(cyl(GAUGE_R, 1.9, (gx, gy, t + 0.6 - 1.9)))
    # annunciator lens slot
    fp = fp.cut(box(7.0, 3.0, t * 2, (ANNUN[0], ANNUN[1], t / 2)))
    # screw holes with counterbore (scale panel screws)
    for ex, ey in EAR_PTS:
        fp = fp.cut(cyl(1.1, t * 2, (ex, ey, -0.1)))
        fp = fp.cut(cyl(2.1, 0.8, (ex, ey, t - 0.8)))
    # toggle switch bushings & knob
    for sx, sy in SWITCHES:
        fp = fp.union(cyl(1.4, 1.2, (sx, sy, t - 0.05)))
    fp = fp.union(cyl(2.8, 0.8, (KNOB[0], KNOB[1], t - 0.05)))
    return fp


def make_switch_levers():
    s = None
    for sx, sy in SWITCHES:
        lever = cq.Workplane().add(cq.Solid.makeCylinder(
            0.45, 4.2, cq.Vector(sx, sy, P["fp_t"] + 1.0), cq.Vector(0, 0.35, 1)))
        ball = cq.Workplane().add(cq.Solid.makeSphere(0.7, cq.Vector(sx, sy + 1.4, P["fp_t"] + 5.0), angleDegrees1=-90, angleDegrees2=90))
        part = lever.union(ball)
        s = part if s is None else s.union(part)
    knob = cyl(2.2, 3.0, (KNOB[0], KNOB[1], P["fp_t"] + 0.7))
    knob = knob.faces(">Z").edges().fillet(0.6)
    # knob grip flutes
    for i in range(12):
        ang = 2 * math.pi * i / 12
        knob = knob.cut(cyl(0.35, 3.4, (KNOB[0] + 2.3 * math.cos(ang), KNOB[1] + 2.3 * math.sin(ang), P["fp_t"] + 0.6)))
    return s.union(knob)


def make_glareshield():
    c, r = arc_center_radius()
    t = 1.6
    depth = 17.0
    a = P["fp_w"] / 2 + 1.5
    band = (cq.Workplane("XY").circle(r + t).circle(r).extrude(depth + P["fp_t"]))
    band = band.translate((0, c, -0.0))
    clip = box(2 * a, 40, 200, (0, P["fp_side_top"] - 3 + 20, 0))
    hood = band.intersect(clip)
    # front lip (pilot side)
    lip_band = (cq.Workplane("XY").circle(r + t).circle(r - 2.2).extrude(1.6)
                .translate((0, c, P["fp_t"] + depth - 1.6)))
    hood = hood.union(lip_band.intersect(clip))
    # rear tab that sits behind the faceplate top edge
    tab = (cq.Workplane("XY").circle(r).circle(r - 3.0).extrude(1.6)
           .translate((0, c, -1.6)))
    tab = tab.intersect(box(60, 40, 10, (-8, P["fp_side_top"] + 20 - 2, 0)))
    hood = hood.union(tab)
    return hood


def make_window():
    w = box(P["win_w"] + 1.6, P["win_h"] + 1.6, 0.5, (P["disp_cx"], P["disp_cy"], P["fp_t"] - 0.25))
    return w


def make_annunciator():
    return box(6.6, 2.6, P["fp_t"] + 0.4, (ANNUN[0], ANNUN[1], P["fp_t"] / 2 + 0.2)).edges(">Z").fillet(0.4)


def make_display():
    cx, cy = P["disp_cx"], P["disp_cy"]
    g = box(P["glass_w"], P["glass_h"], P["glass_t"], (cx, cy, 0.2 + P["glass_t"] / 2))
    # FPC tail folding back toward the PCB (top edge)
    fpc = box(16.0, 0.25, 3.4, (cx, cy + P["glass_h"] / 2 - 1.0, 0.2 - 1.7))
    fpc2 = box(16.0, 3.0, 0.25, (cx, cy + P["glass_h"] / 2 - 2.5, -3.3 + 0.0))
    return g.union(fpc).union(fpc2)


PCB_HOLES = [(-21.0, -10.0), (-21.0, 10.0), (21.0, -10.0), (21.0, 10.0)]


def make_pcb():
    cx, cy = P["disp_cx"], P["disp_cy"]
    zf = P["pcb_front_z"]
    t = P["pcb_t"]
    b = box(P["pcb_w"], P["pcb_h"], t, (cx, cy, zf - t / 2)).edges("|Z").fillet(1.5)
    for hx, hy in PCB_HOLES:
        b = b.cut(cyl(1.1, 4, (cx + hx, cy + hy, zf - 2)))
    return b


def make_pcb_components():
    """Returns dict name -> (shape, color)."""
    cx, cy = P["disp_cx"], P["disp_cy"]
    zb = P["pcb_front_z"] - P["pcb_t"]  # back face of PCB (components grow toward -z)
    comps = {}

    def on_back(w, h, d, x, y):
        return box(w, h, d, (cx + x, cy + y, zb - d / 2))

    # ESP32-S3-MINI-1 module: PCB + shield can
    esp = on_back(15.4, 20.5, 0.8, -13.0, 0.5).union(on_back(12.5, 13.0, 2.4, -13.0, 2.6))
    comps["esp32s3_module"] = (esp, "silver")
    comps["usb_c"] = (on_back(7.35, 8.94, 3.2, 20.5, -1.0), "silver")
    comps["imu_icm42688"] = (on_back(2.5, 3.0, 0.9, 1.0, -4.0), "chip")
    comps["baro_bmp390"] = (on_back(2.0, 2.0, 0.75, 4.5, 6.0), "silver")
    comps["buck_ic"] = (on_back(3.0, 3.0, 1.0, 9.0, -6.0), "chip")
    comps["inductor"] = (on_back(4.0, 4.0, 2.0, 14.0, -6.0), "dark")
    jst = None
    for i, x in enumerate([-12.0, -3.0, 6.0]):
        j = on_back(6.0, 4.25, 2.95, x, -10.6)
        j = j.cut(box(4.8, 3.0, 2.4, (cx + x, cy - 10.6 - 0.9, zb - 2.95 / 2 - 0.4)))
        jst = j if jst is None else jst.union(j)
    comps["jst_sh_x3"] = (jst, "ivory")
    comps["jst_gh_power"] = (on_back(7.0, 4.5, 4.25, 8.0, 10.3), "ivory")
    caps = None
    for (x, y) in [(1.0, 2.0), (3.0, 2.0), (6.0, 1.0), (11.0, 0.5), (11.0, 2.5), (16.0, 4.0), (-3.0, -6.0), (4.0, -9.0)]:
        cpart = on_back(1.0, 0.5, 0.5, x, y)
        caps = cpart if caps is None else caps.union(cpart)
    comps["passives"] = (caps, "tan")
    # display FPC connector on the front side
    comps["fpc_connector"] = (box(18.0, 4.0, 1.2, (cx, cy + 9.5, P["pcb_front_z"] + 0.6)), "ivory")
    return comps


def make_housing():
    w, h, d, wall = P["hs_w"], P["hs_h"], P["hs_d"], P["hs_wall"]
    cx, cy = P["disp_cx"], P["disp_cy"]
    outer = box(w, h, d, (cx, cy, -d / 2)).edges("|Z").fillet(3.0).edges("<Z").fillet(1.5)
    inner = box(w - 2 * wall, h - 2 * wall, d, (cx, cy, -d / 2 + wall)).edges("|Z").fillet(1.6)
    hs = outer.cut(inner)
    # ears with heat-set inserts (screws come from the panel front)
    for ex, ey in EAR_PTS:
        sx = -1 if ex < cx else 1
        ear = box(6.5, 6.0, 4.0, (ex - sx * 0.25, ey, -2.0)).edges("|Z").fillet(1.0)
        hs = hs.union(ear)
        hs = hs.cut(cyl(1.6, 4.2, (ex, ey, -4.1)))
    # PCB standoffs
    zb = P["pcb_front_z"] - P["pcb_t"]
    for hx, hy in PCB_HOLES:
        post = cyl(2.2, (-d + wall) * -1 + zb + 0.0, (cx + hx, cy + hy, -d + wall - 0.01))
        hs = hs.union(post)
        hs = hs.cut(cyl(0.8, 6, (cx + hx, cy + hy, zb - 5.5)))
    # USB-C access slot (right wall)
    hs = hs.cut(box(6, 10.5, 4.4, (cx + w / 2, cy - 1.0, zb - 1.6)))
    # baro vents on back wall (with foam inside against prop-wash)
    for i in range(3):
        for j in range(2):
            hs = hs.cut(cyl(0.6, 4, (cx + 2.5 + i * 2.2, cy + 5.0 + j * 2.2, -d - 1)))
    # cable exit slot (bottom wall)
    hs = hs.cut(box(20, 6, 3.4, (cx - 3.0, cy - h / 2, zb - 2.4)))
    # pivot bosses on both side walls (tilt adjust +-15 deg)
    py, pz = P["pivot_local_y"], P["pivot_local_z"]
    for side in (-1, 1):
        x0 = cx + side * w / 2
        boss = cyl(3.0, 3.0, (x0 if side > 0 else x0 - 3.0, py, pz), axis="X")
        hs = hs.union(boss)
        hs = hs.cut(cyl(0.8, 8, (x0 - 4 if side > 0 else x0 - 4, py, pz), axis="X"))
    return hs


def make_screws(length=7.0):
    s = None
    for ex, ey in EAR_PTS:
        z_head = P["fp_t"] - 0.8
        head = cyl(1.9, 0.8, (ex, ey, z_head))
        head = head.cut(box(2.6, 0.5, 0.5, (ex, ey, z_head + 0.8)))
        shank = cyl(1.0, length, (ex, ey, z_head - length))
        part = head.union(shank)
        s = part if s is None else s.union(part)
    return s


def make_inserts():
    s = None
    for ex, ey in EAR_PTS:
        ins = cyl(1.6, 3.5, (ex, ey, -3.8)).cut(cyl(1.0, 4, (ex, ey, -4)))
        s = ins if s is None else s.union(ins)
    return s


# ----------------------------------------------------------------------------
# World-frame parts
# ----------------------------------------------------------------------------
def pivot_world():
    return local_to_world_pt(0, P["pivot_local_y"], P["pivot_local_z"])


def make_bracket():
    px, _, pz = pivot_world()
    w = P["hs_w"]
    cx = P["disp_cx"]
    # Y positions of the boss ends (world Y = -local x)
    y_left = -(cx - w / 2 - 3.0)   # local -x side -> world +Y
    y_right = -(cx + w / 2 + 3.0)
    tz = P["tray_t"]
    base_y0, base_y1 = y_right - 3.0, y_left + 3.0
    base = box(14.0, base_y1 - base_y0, 2.0, (px, (base_y0 + base_y1) / 2, tz + 1.0)).edges("|Z").fillet(2.0)
    br = base
    for y0 in (y_left + 0.2, y_right - 2.7):
        up = (cq.Workplane("XZ", origin=(0, y0 + 2.5, 0))
              .moveTo(px - 4.0, tz + 2.0).lineTo(px + 4.0, tz + 2.0).lineTo(px + 3.5, pz)
              .threePointArc((px, pz + 3.5), (px - 3.5, pz)).close().extrude(2.5))
        br = br.union(up)
        # tilt arc slot hint + pivot hole
        br = br.cut(cyl(1.1, 10, (px, y0 - 3, pz), axis="Y"))
        # gusset
        g = (cq.Workplane("XZ", origin=(0, y0 + 2.5, 0))
             .moveTo(px + 4.0, tz + 2.0).lineTo(px + 7.0, tz + 2.0).lineTo(px + 4.0, tz + 9.0).close().extrude(2.5))
        br = br.union(g)
    # mounting holes
    for yy in (base_y0 + 6, base_y1 - 6, (base_y0 + base_y1) / 2):
        br = br.cut(cyl(1.1, 5, (px + 3.5, yy, 0)))
    return br


def make_tray():
    x0, x1, w, t = P["tray_x0"], P["tray_x1"], P["tray_w"], P["tray_t"]
    tr = box(x1 - x0, w, t, ((x0 + x1) / 2, 0, t / 2)).edges("|Z").fillet(8.0)
    # side rails
    for s in (-1, 1):
        rail = box(x1 - x0 - 16, 2.0, 5.0, ((x0 + x1) / 2, s * (w / 2 - 1.0), t + 2.5))
        tr = tr.union(rail)
    # lightening slots (keep mount areas solid)
    for xs in (-46.0, -26.0):
        for ys in (-28.0, 28.0):
            sl = (cq.Workplane("XY").center(xs, ys).slot2D(14, 7, 0).extrude(5).translate((0, 0, -1)))
            tr = tr.cut(sl)
    for ys in (-28.0, 28.0):
        tr = tr.cut(cq.Workplane("XY").center(-96.0, ys).slot2D(12, 6, 90).extrude(5).translate((0, 0, -1)))
    # wire channel groove (center line, pilot -> panel)
    tr = tr.cut(box(50, 5, 1.0, (-30, 0, t)))
    # holes for bracket and pilot base
    return tr


def make_pilot():
    px = P["pilot_x"]
    tz = P["tray_t"]
    head_c = (px, 0, 33.0)
    head_r = 12.6
    base = box(24, 40, 2.5, (px - 2, 0, tz + 1.25)).edges("|Z").fillet(3)
    torso = box(17, 38, 16, (px - 3, 0, tz + 2.5 + 8.0)).edges().fillet(5.5)
    neck = cyl(5.0, 7, (px - 1.5, 0, tz + 2.5 + 14))
    head = cq.Workplane().add(cq.Solid.makeSphere(head_r, cq.Vector(*head_c), angleDegrees1=-90, angleDegrees2=90))
    body = base.union(torso).union(neck).union(head)
    # harness straps (scale detail)
    for s in (-1, 1):
        strap = box(1.0, 3.0, 14.0, (px + 5.6, s * 7.5, tz + 10.5))
        body = body.union(strap)
    # split plane for the removable helmet cap
    cam_top = head_c[2] + 7.2
    lower = body.cut(box(60, 60, 40, (px, 0, cam_top + 20)))
    cap = cq.Workplane().add(cq.Solid.makeSphere(head_r, cq.Vector(*head_c), angleDegrees1=-90, angleDegrees2=90))
    cap = cap.cut(box(60, 60, 40, (px, 0, cam_top - 20)))
    # helmet ridge and goggles strap
    ridge = box(2 * head_r, 2.0, 2.0, (px, 0, head_c[2] + head_r - 0.3)).intersect(
        cq.Workplane().add(cq.Solid.makeSphere(head_r + 0.9, cq.Vector(*head_c))))
    cap = cap.union(ridge)
    # camera pocket (open to the top, closed by the cap)
    pocket = box(9.4, 14.4, 14.6, (px - 0.5, 0, head_c[2] + 0.1))
    lower = lower.cut(pocket)
    lower = lower.cut(cyl(4.4, 12, (px + 3.5, 0, head_c[2]), axis="X"))      # lens window
    lower = lower.cut(cyl(2.2, 30, (px - 3.0, 0, head_c[2] - 24)))           # cable channel
    lower = lower.cut(cyl(1.1, 10, (px - 9.0, -15.0, -1)))
    lower = lower.cut(cyl(1.1, 10, (px - 9.0, 15.0, -1)))
    # goggles band on the face around the lens
    gog = cyl(5.6, 1.6, (px + head_r - 1.8, 0, head_c[2]), axis="X").cut(cyl(4.4, 5, (px + head_r - 3, 0, head_c[2]), axis="X"))
    lower = lower.union(gog)
    return lower, cap, head_c


def make_camera(head_c):
    px, _, hz = head_c
    body = box(9.0, 14.0, 14.0, (px - 0.5, 0, hz)).edges("|X").fillet(1.0)
    lens = cyl(4.0, 6.0, (px + 4.0, 0, hz), axis="X")
    ring = cyl(3.2, 1.0, (px + 10.0, 0, hz), axis="X")
    return body.union(lens).union(ring)


def make_gps():
    x, t = -93.0, P["tray_t"]
    holder = box(19, 19, 2.0, (x, 0, t + 1.0)).edges("|Z").fillet(2)
    for s in (-1, 1):
        holder = holder.union(box(19, 1.6, 4.0, (x, s * 8.3, t + 4.0)))
    board = box(15, 15, 1.2, (x, 0, t + 2.0 + 0.6))
    patch = box(12, 12, 4.0, (x, 0, t + 3.2 + 2.0))
    return holder, board.union(patch)


# ----------------------------------------------------------------------------
# Build
# ----------------------------------------------------------------------------
COLORS = {
    "printed_dark": (0.16, 0.17, 0.19),
    "printed_grey": (0.42, 0.44, 0.47),
    "printed_orange": (0.93, 0.45, 0.12),
    "printed_olive": (0.36, 0.40, 0.27),
    "printed_tan": (0.78, 0.70, 0.55),
    "pcb": (0.05, 0.32, 0.20),
    "silver": (0.78, 0.79, 0.80),
    "chip": (0.10, 0.10, 0.11),
    "dark": (0.20, 0.20, 0.22),
    "ivory": (0.92, 0.90, 0.82),
    "tan": (0.70, 0.55, 0.38),
    "glass": (0.05, 0.06, 0.08),
    "clear": (0.75, 0.88, 0.95),
    "amber": (1.0, 0.62, 0.05),
    "steel": (0.62, 0.64, 0.66),
    "brass": (0.80, 0.66, 0.30),
    "black": (0.06, 0.06, 0.07),
    "blue_pcb": (0.08, 0.18, 0.55),
}


def build():
    parts = []  # (id, name_uk, shape_world, color, explode_vec_world, printable)

    def add_local(pid, name, shape, color, explode_local, printable=False, group=None):
        world = cq.Workplane().add(cq.Shape.cast(_transform(shape.val().wrapped)))
        parts.append(dict(id=pid, name=name, shape=world, color=color,
                          explode=local_to_world_vec(*explode_local), printable=printable, group=group))

    def add_world(pid, name, shape, color, explode, printable=False, group=None):
        parts.append(dict(id=pid, name=name, shape=shape, color=color,
                          explode=explode, printable=printable, group=group))

    # panel stack (exploded along the viewing axis toward the pilot / nose)
    add_local("glareshield", "Козирок (антиблік)", make_glareshield(), "printed_dark", (0, 30, 26), True, 8)
    add_local("window", "Антибліковий екран 0.5 мм", make_window(), "clear", (0, 0, 34), False, 7)
    add_local("screws", "Гвинти M2×7 (4 шт)", make_screws(), "steel", (0, 0, 50), False, 9)
    add_local("annunciator", "Лінза сигнальної лампи", make_annunciator(), "amber", (0, 0, 20), False, 6)
    add_local("levers", "Тумблери та ручка (декор)", make_switch_levers(), "silver", (0, 0, 20), False, 6)
    add_local("faceplate", "Лицьова панель приладів", make_faceplate(), "printed_grey", (0, 0, 20), True, 6)
    add_local("display", "Дисплей 1.9\" IPS 170×320", make_display(), "glass", (0, 0, 0), False, 5)
    add_local("pcb", "Головна плата (ESP32-S3)", make_pcb(), "pcb", (0, 0, -18), False, 4)
    for name, (shape, col) in make_pcb_components().items():
        add_local("pcb_" + name, name, shape, col, (0, 0, -18), False, 4)
    add_local("inserts", "Різьбові вставки M2 (4 шт)", make_inserts(), "brass", (0, 0, -48), False, 9)
    add_local("housing", "Задній корпус з шарнірами", make_housing(), "printed_dark", (0, 0, -60), True, 3)

    # mounting, tray, pilot
    add_world("bracket", "Кронштейн нахилу панелі", make_bracket(), "printed_orange", (22, 0, -22), True, 2)
    add_world("tray", "Лоток кабіни", make_tray(), "printed_dark", (0, 0, -30), True, 1)
    lower, cap, head_c = make_pilot()
    add_world("pilot", "Пілот-бюст (тримач камери)", lower, "printed_olive", (-12, 0, -8), True, 10)
    add_world("camera", "FPV-камера Caddx Ant 14×14", make_camera(head_c), "black", (-12, 0, 22), False, 11)
    add_world("helmet", "Шолом (кришка камери)", cap, "printed_tan", (-12, 0, 40), True, 12)
    holder, gps = make_gps()
    add_world("gps_holder", "Тримач GPS", holder, "printed_dark", (-12, 0, -8), True, 13)
    add_world("gps", "GPS M10 (опційно)", gps, "blue_pcb", (-12, 0, 16), False, 13)
    return parts


def export(parts):
    os.makedirs(os.path.join(OUT, "stl"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "step"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "render_mesh"), exist_ok=True)
    asm = cq.Assembly(name="MicroCockpit")
    meta = []
    for p in parts:
        shape = p["shape"].val()
        col = COLORS[p["color"]]
        asm.add(shape, name=p["id"], color=cq.Color(*col))
        mesh_path = os.path.join(OUT, "render_mesh", p["id"] + ".stl")
        cq.exporters.export(cq.Workplane().add(shape), mesh_path, tolerance=0.02, angularTolerance=0.1)
        if p["printable"]:
            cq.exporters.export(cq.Workplane().add(shape), os.path.join(OUT, "stl", p["id"] + ".stl"),
                                tolerance=0.01, angularTolerance=0.1)
            cq.exporters.export(cq.Workplane().add(shape), os.path.join(OUT, "step", p["id"] + ".step"))
        bb = shape.BoundingBox()
        meta.append(dict(id=p["id"], name=p["name"], color=col, explode=list(p["explode"]),
                         printable=p["printable"], group=p["group"], volume_mm3=round(shape.Volume(), 1),
                         bbox=[bb.xmin, bb.ymin, bb.zmin, bb.xmax, bb.ymax, bb.zmax]))
    asm.save(os.path.join(OUT, "step", "MicroCockpit_assembly.step"))
    # derived geometry for renderers
    cx, cy = P["disp_cx"], P["disp_cy"]
    z_act = 0.2 + P["glass_t"] + 0.02
    aw, ah = P["active_w"], P["active_h"]
    screen = dict(origin=local_to_world_pt(cx - aw / 2, cy - ah / 2, z_act),
                  p1=local_to_world_pt(cx + aw / 2, cy - ah / 2, z_act),
                  p2=local_to_world_pt(cx - aw / 2, cy + ah / 2, z_act))
    gauges = []
    for gx, gy in GAUGES:
        zg = P["fp_t"] + 0.6 - 1.9 + 0.03
        gauges.append(dict(origin=local_to_world_pt(gx - GAUGE_R, gy - GAUGE_R, zg),
                           p1=local_to_world_pt(gx + GAUGE_R, gy - GAUGE_R, zg),
                           p2=local_to_world_pt(gx - GAUGE_R, gy + GAUGE_R, zg)))
    _, cap, head_c = make_pilot()
    info = dict(parts=meta, screen=screen, gauges=gauges, camera_eye=[head_c[0] + 11.0, 0, head_c[2]],
                panel_explode=local_to_world_vec(0, 0, 20), params=P)
    with open(os.path.join(OUT, "parts.json"), "w") as f:
        json.dump(info, f, ensure_ascii=False, indent=1)
    return info


if __name__ == "__main__":
    parts = build()
    info = export(parts)
    for m in info["parts"]:
        print(f"{m['id']:28s} vol={m['volume_mm3']:9.1f}  printable={m['printable']}")
