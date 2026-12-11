"""
Offscreen renders of the MicroCockpit assembly (VTK, EGL).
python render.py  ->  renders/*.png
"""
import json
import math
import os
import sys

import numpy as np
import vtk
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
REN = os.path.join(HERE, "renders")
UI = os.path.join(HERE, "..", "ui", "out")
os.makedirs(REN, exist_ok=True)
INFO = json.load(open(os.path.join(OUT, "parts.json")))
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT_R = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"

GROUP_NAMES = {
    1: "Лоток кабіни (друк PETG)",
    2: "Кронштейн нахилу панелі",
    3: "Задній корпус з шарнірами",
    4: "Плата ESP32-S3 + IMU + барометр",
    5: "Дисплей 1.9\" IPS 170×320",
    6: "Лицьова панель + тумблери, лампа",
    7: "Антибліковий екран",
    8: "Козирок від сонця",
    9: "Гвинти M2 + різьбові вставки",
    10: "Пілот-бюст (тримач камери)",
    11: "FPV-камера 14×14 мм",
    12: "Шолом-кришка камери",
    13: "GPS M10 у тримачі (опційно)",
}


def load_mesh(pid):
    r = vtk.vtkSTLReader()
    r.SetFileName(os.path.join(OUT, "render_mesh", pid + ".stl"))
    r.Update()
    n = vtk.vtkPolyDataNormals()
    n.SetInputConnection(r.GetOutputPort())
    n.SetFeatureAngle(35)
    n.SplittingOn()
    n.Update()
    return n.GetOutput()


def textured_quad(origin, p1, p2, img_path, offset=(0, 0, 0)):
    ps = vtk.vtkPlaneSource()
    ps.SetOrigin(*(np.array(origin) + offset))
    ps.SetPoint1(*(np.array(p1) + offset))
    ps.SetPoint2(*(np.array(p2) + offset))
    ps.SetResolution(1, 1)
    rd = vtk.vtkPNGReader()
    rd.SetFileName(img_path)
    tex = vtk.vtkTexture()
    tex.SetInputConnection(rd.GetOutputPort())
    tex.InterpolateOn()
    tex.MipmapOn()
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(ps.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.SetTexture(tex)
    pr = a.GetProperty()
    pr.SetAmbient(0.55)
    pr.SetDiffuse(0.45)
    pr.SetSpecular(0.25)
    pr.SetSpecularPower(60)
    pr.LightingOn()
    return a


def disc_texture(origin, p1, p2, img_path, offset=(0, 0, 0)):
    """Circular decal: plane + alpha mask baked into the texture."""
    im = Image.open(img_path).convert("RGBA")
    n = im.size[0]
    mask = Image.new("L", im.size, 0)
    ImageDraw.Draw(mask).ellipse([1, 1, n - 2, n - 2], fill=255)
    im.putalpha(mask)
    p = img_path.replace(".png", "_rgba.png")
    im.save(p)
    a = textured_quad(origin, p1, p2, p, offset)
    return a


def make_scene(explode=0.0, show_labels=False, size=(1800, 1150), hide=(), screen="pfd_glass.png"):
    ren = vtk.vtkRenderer()
    ren.GradientBackgroundOn()
    ren.SetBackground(0.86, 0.88, 0.91)
    ren.SetBackground2(0.98, 0.98, 0.99)
    ren.SetUseFXAA(True)
    actors = {}
    centers = {}
    for p in INFO["parts"]:
        if p["id"] in hide:
            continue
        mesh = load_mesh(p["id"])
        m = vtk.vtkPolyDataMapper()
        m.SetInputData(mesh)
        a = vtk.vtkActor()
        a.SetMapper(m)
        off = np.array(p["explode"]) * explode
        a.SetPosition(*off)
        pr = a.GetProperty()
        pr.SetColor(*p["color"])
        pr.SetAmbient(0.18)
        pr.SetDiffuse(0.78)
        pr.SetSpecular(0.18)
        pr.SetSpecularPower(25)
        cid = p["id"]
        if cid == "window":
            pr.SetOpacity(0.18)
            pr.SetSpecular(0.9)
            pr.SetSpecularPower(90)
        if cid in ("display",):
            pr.SetSpecular(0.8)
            pr.SetSpecularPower(80)
        if cid in ("screws", "levers", "pcb_esp32s3_module", "pcb_usb_c", "inserts"):
            pr.SetSpecular(0.7)
            pr.SetSpecularPower(50)
            pr.SetDiffuse(0.6)
        if cid == "annunciator":
            pr.SetAmbient(0.6)
        ren.AddActor(a)
        actors[cid] = a
        bb = p["bbox"]
        c0 = np.array([(bb[0] + bb[3]) / 2, (bb[1] + bb[4]) / 2, (bb[2] + bb[5]) / 2])
        centers[cid] = (c0, c0 + off, p["group"])
    # textures: main screen (moves with display), gauge dials (move with faceplate)
    disp = next(p for p in INFO["parts"] if p["id"] == "display")
    fp = next(p for p in INFO["parts"] if p["id"] == "faceplate")
    sc = INFO["screen"]
    if "display" not in hide:
        ren.AddActor(textured_quad(sc["origin"], sc["p1"], sc["p2"], os.path.join(UI, screen),
                                   np.array(disp["explode"]) * explode))
    for g, tex in zip(INFO["gauges"], ("gauge_clock.png", "gauge_compass.png")):
        if "faceplate" not in hide:
            ren.AddActor(disc_texture(g["origin"], g["p1"], g["p2"], os.path.join(UI, tex),
                                      np.array(fp["explode"]) * explode))
    # lights: key / fill / rim
    ren.RemoveAllLights()
    for pos, inten, col in (((-300, 260, 420), 0.85, (1, 0.98, 0.95)),
                            ((-120, -380, 160), 0.38, (0.85, 0.9, 1.0)),
                            ((380, 120, 300), 0.45, (1, 1, 1)),
                            ((-200, 0, -200), 0.15, (1, 1, 1))):
        L = vtk.vtkLight()
        L.SetLightTypeToSceneLight()
        L.SetPosition(*pos)
        L.SetFocalPoint(-40, 0, 20)
        L.SetIntensity(inten)
        L.SetColor(*col)
        ren.AddLight(L)
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.AddRenderer(ren)
    win.SetSize(*size)
    return ren, win, actors, centers


def add_ssao(ren, radius=6.0):
    basic = vtk.vtkRenderStepsPass()
    ssao = vtk.vtkSSAOPass()
    ssao.SetRadius(radius)
    ssao.SetBias(0.05)
    ssao.SetKernelSize(128)
    ssao.BlurOn()
    ssao.SetDelegatePass(basic)
    ren.SetPass(ssao)


def set_cam(ren, pos, focal, up=(0, 0, 1), angle=30):
    cam = ren.GetActiveCamera()
    cam.SetPosition(*pos)
    cam.SetFocalPoint(*focal)
    cam.SetViewUp(*up)
    cam.SetViewAngle(angle)
    ren.ResetCameraClippingRange()


def grab(win, path):
    win.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(win)
    w2i.SetInputBufferTypeToRGB()
    w2i.ReadFrontBufferOff()
    w2i.Update()
    wr = vtk.vtkPNGWriter()
    wr.SetFileName(path)
    wr.SetInputConnection(w2i.GetOutputPort())
    wr.Write()


def world_to_px(ren, win, p):
    c = vtk.vtkCoordinate()
    c.SetCoordinateSystemToWorld()
    c.SetValue(*p)
    x, y = c.GetComputedDoubleDisplayValue(ren)
    return x, win.GetSize()[1] - y


def dashed_lines(ren, centers, groups_to_draw):
    seen = set()
    for cid, (c0, c1, g) in centers.items():
        if g not in groups_to_draw or g in seen or np.linalg.norm(c1 - c0) < 1:
            continue
        seen.add(g)
        d = c1 - c0
        L = np.linalg.norm(d)
        n = int(L / 3.0)
        pts = vtk.vtkPoints()
        lines = vtk.vtkCellArray()
        for i in range(0, n, 2):
            a = c0 + d * (i / n)
            b = c0 + d * (min(i + 1, n) / n)
            id0 = pts.InsertNextPoint(*a)
            id1 = pts.InsertNextPoint(*b)
            ln = vtk.vtkLine()
            ln.GetPointIds().SetId(0, id0)
            ln.GetPointIds().SetId(1, id1)
            lines.InsertNextCell(ln)
        pd = vtk.vtkPolyData()
        pd.SetPoints(pts)
        pd.SetLines(lines)
        m = vtk.vtkPolyDataMapper()
        m.SetInputData(pd)
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.GetProperty().SetColor(0.15, 0.45, 0.85)
        a.GetProperty().SetLineWidth(2.0)
        a.GetProperty().LightingOff()
        ren.AddActor(a)


def annotate(path, ren, win, anchors, title, subtitle, legend=True, scale=1.0):
    img = Image.open(path).convert("RGB")
    d = ImageDraw.Draw(img)
    W, H = img.size
    fb = ImageFont.truetype(FONT, int(22 * scale))
    fs = ImageFont.truetype(FONT_R, int(17 * scale))
    ft = ImageFont.truetype(FONT, int(34 * scale))
    fst = ImageFont.truetype(FONT_R, int(20 * scale))
    # balloons
    placed = []
    for g, (wp, dirv) in sorted(anchors.items()):
        x, y = world_to_px(ren, win, wp)
        bx, by = x + dirv[0] * scale, y + dirv[1] * scale
        r = 17 * scale
        d.line([(x, y), (bx, by)], fill=(30, 30, 35), width=max(1, int(2 * scale)))
        d.ellipse([x - 4, y - 4, x + 4, y + 4], fill=(30, 30, 35))
        d.ellipse([bx - r, by - r, bx + r, by + r], fill=(255, 255, 255), outline=(30, 30, 35), width=max(1, int(2.5 * scale)))
        t = str(g)
        l, tp, rr, b = d.textbbox((0, 0), t, font=fb)
        d.text((bx - (rr - l) / 2 - l, by - (b - tp) / 2 - tp), t, font=fb, fill=(20, 20, 25))
    d.text((40 * scale, 30 * scale), title, font=ft, fill=(20, 24, 30))
    d.text((40 * scale, 74 * scale), subtitle, font=fst, fill=(70, 75, 85))
    if legend:
        x0, y0 = W - 470 * scale, 30 * scale
        rows = sorted(anchors.keys())
        h = (len(rows) * 30 + 22) * scale
        d.rounded_rectangle([x0, y0, W - 30 * scale, y0 + h], radius=12, fill=(255, 255, 255), outline=(200, 205, 212), width=2)
        for i, g in enumerate(rows):
            yy = y0 + (14 + i * 30) * scale
            d.ellipse([x0 + 14 * scale, yy, x0 + 38 * scale, yy + 24 * scale], outline=(30, 30, 35), width=2)
            t = str(g)
            l, tp, rr, b = d.textbbox((0, 0), t, font=fs)
            d.text((x0 + 26 * scale - (rr - l) / 2 - l, yy + 12 * scale - (b - tp) / 2 - tp), t, font=fs, fill=(20, 20, 25))
            d.text((x0 + 48 * scale, yy + 2 * scale), GROUP_NAMES[g], font=fs, fill=(30, 32, 38))
    img.save(path)


def group_anchor(centers, g, pick=None):
    pts = [c1 for cid, (c0, c1, gg) in centers.items() if gg == g and (pick is None or cid == pick)]
    return np.mean(pts, axis=0)


def main(which=None):
    size = (1800, 1150)
    jobs = which or ["hero", "exploded", "exploded_rear", "panel_front", "pilot_view", "top", "themes"]
    if "hero" in jobs:
        ren, win, actors, centers = make_scene(0.0, size=size)
        add_ssao(ren)
        set_cam(ren, (-205, 150, 125), (-42, 4, 22), angle=30)
        p = os.path.join(REN, "01_assembled.png")
        grab(win, p)
        annotate(p, ren, win, {}, "MicroCockpit — живий кокпіт для RC-літака",
                 "Зібраний модуль: лоток, панель приладів з дисплеєм 1.9\", пілот-бюст з FPV-камерою, GPS", legend=False)
    if "exploded" in jobs:
        ren, win, actors, centers = make_scene(1.0, size=size)
        add_ssao(ren)
        dashed_lines(ren, centers, range(1, 14))
        set_cam(ren, (-150, 285, 175), (-38, 4, 32), angle=34)
        p = os.path.join(REN, "02_exploded.png")
        grab(win, p)
        A = {
            1: (np.array([-62.0, 40.0, 2.0]), (-30, 80)),
            2: (group_anchor(centers, 2) + np.array([0, 30, 0]), (-50, 60)),
            3: (group_anchor(centers, 3) + np.array([0, 20, 10]), (60, -70)),
            4: (group_anchor(centers, 4, "pcb") + np.array([0, 5, 8]), (80, -60)),
            5: (group_anchor(centers, 5) + np.array([0, -12, 5]), (90, -40)),
            6: (group_anchor(centers, 6, "faceplate") + np.array([0, 30, -10]), (-60, 70)),
            7: (group_anchor(centers, 7), (-80, -10)),
            8: (group_anchor(centers, 8) + np.array([0, 20, 0]), (-60, -60)),
            9: (group_anchor(centers, 9, "screws") + np.array([0, 30, 0]), (-70, -40)),
            10: (group_anchor(centers, 10, "pilot") + np.array([0, 8, -5]), (-70, 40)),
            11: (group_anchor(centers, 11), (-80, -10)),
            12: (group_anchor(centers, 12), (-60, -50)),
            13: (group_anchor(centers, 13, "gps"), (-60, -50)),
        }
        annotate(p, ren, win, A, "Розібраний вигляд — порядок складання",
                 "Пунктир показує, куди встає кожна деталь. Друковані деталі: PETG/ASA, 0.2 мм шар")
    if "exploded_rear" in jobs:
        ren, win, actors, centers = make_scene(1.0, size=size, hide=("tray", "pilot", "camera", "helmet", "gps", "gps_holder"))
        add_ssao(ren, 4.0)
        dashed_lines(ren, centers, range(2, 10))
        set_cam(ren, (170, -210, 120), (-18, 6, 30), angle=33)
        p = os.path.join(REN, "03_panel_exploded_rear.png")
        grab(win, p)
        A = {
            2: (group_anchor(centers, 2), (60, 60)),
            3: (group_anchor(centers, 3, "housing") + np.array([0, 0, 12]), (70, -60)),
            4: (group_anchor(centers, 4, "pcb_esp32s3_module"), (90, 40)),
            5: (group_anchor(centers, 5) + np.array([0, 10, 0]), (-60, -70)),
            6: (group_anchor(centers, 6, "faceplate") + np.array([0, -25, -8]), (-60, 60)),
            8: (group_anchor(centers, 8), (-60, -60)),
            9: (group_anchor(centers, 9, "inserts"), (80, 50)),
        }
        annotate(p, ren, win, A, "Панель приладів: вигляд ззаду",
                 "Плата кріпиться на 4 стійки корпусу; USB-C і роз'єми JST-SH виходять крізь корпус")
    if "panel_front" in jobs:
        ren, win, actors, centers = make_scene(0.0, size=(1600, 1000), hide=("pilot", "camera", "helmet", "gps", "gps_holder"))
        add_ssao(ren, 3.0)
        set_cam(ren, (-150, -25, 52), (0, 4, 30), angle=26)
        p = os.path.join(REN, "04_panel_front.png")
        grab(win, p)
        annotate(p, ren, win, {}, "Панель приладів 86 мм", "Екран 1.9\" IPS 170×320 (тема «Glass PFD»), два аналогові резервні прилади, тумблери, сигнальна лампа", legend=False, scale=0.9)
    if "themes" in jobs:
        for i, scr in enumerate(("pfd_glass.png", "sixpack_classic.png", "warbird.png")):
            ren, win, actors, centers = make_scene(0.0, size=(1200, 700), hide=("pilot", "camera", "helmet", "gps", "gps_holder", "tray", "bracket"), screen=scr)
            add_ssao(ren, 3.0)
            set_cam(ren, (-235, 4, 38), (0, 4, 33), angle=17)
            grab(win, os.path.join(REN, f"07_theme_{i + 1}.png"))
    if "pilot_view" in jobs:
        # what the FPV camera inside the pilot's head sees
        ren, win, actors, centers = make_scene(0.0, size=(1600, 900), hide=("camera", "helmet", "gps", "pilot"))
        ren.SetBackground(0.55, 0.72, 0.92)
        ren.SetBackground2(0.30, 0.50, 0.82)
        add_ssao(ren, 3.0)
        eye = INFO["camera_eye"]
        set_cam(ren, (eye[0] + 2, 0, eye[2] + 1), (0, -4, 26), angle=80)
        p = os.path.join(REN, "05_pilot_camera_view.png")
        grab(win, p)
        img = Image.open(p)
        d = ImageDraw.Draw(img)
        f = ImageFont.truetype(FONT, 26)
        d.text((30, 24), "Вигляд з FPV-камери в шоломі пілота (симуляція, FOV ~ 90°)", font=f, fill=(255, 255, 255))
        img.save(p)
    if "top" in jobs:
        ren, win, actors, centers = make_scene(0.0, size=(1600, 1000))
        add_ssao(ren)
        set_cam(ren, (-45, 0, 330), (-45, 0, 0), up=(1, 0, 0), angle=30)
        p = os.path.join(REN, "06_top.png")
        grab(win, p)
        annotate(p, ren, win, {}, "Вигляд зверху", "Габарит лотка 118 × 92 мм — під фюзеляж scale-літака з розмахом 1.0–1.5 м", legend=False, scale=0.9)


if __name__ == "__main__":
    main(sys.argv[1:] or None)
