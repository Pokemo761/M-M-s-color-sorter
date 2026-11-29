"""concept.py -- CONCEPT render of the finished sorter.
Feeder module = real Phase-1 CAD. Chute, bins, frame, NUCLEO tray = preliminary placeholders."""
import os, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import cadquery as cq
from params import P, polar
import parts as X
from build import servo_dummy
from render import mesh, draw, OUT

p = P()
p.hopper_reach, p.hopper_half_w, p.hopper_h = 62.0, 38.0, 70.0   # bigger final-style hopper
d = p.d()

FROT = 270.0 - p.ang_rel          # rotate feeder so RELEASE points to the front (-Y)
FX, FY, FZ = 0.0, 40.0, 150.0     # feeder axis position, floor-top height
PIV = (0.0, FY - p.r_pocket, 0.0) # chute pivot directly under the spout


def feeder(wp):
    return wp.rotate((0, 0, 0), (0, 0, 1), FROT).translate((FX, FY, FZ))


items = []
C = lambda *c: tuple(v / 255 for v in c)

# --- frame
items.append((X.box(220, 220, 5).edges("|Z").fillet(6), C(200, 200, 205), 1))
items.append((X.box(0.6, 220, 0.4, 0, 0, 5), C(150, 150, 155), 1))          # seam base_section_A | B
for sx in (-1, 1):
    for sy in (-1, 1):
        lx, ly = sx * p.corner_hole_off, sy * p.corner_hole_off
        a = math.radians(FROT)
        gx, gy = FX + lx * math.cos(a) - ly * math.sin(a), FY + lx * math.sin(a) + ly * math.cos(a)
        items.append((X.box(10, 10, FZ - p.base_t - 5, gx, gy, 5).edges("|Z").fillet(2), C(170, 170, 178), 1))

# --- feeder module (real CAD)
for wp, col in ((X.feeder_base(p), C(30, 30, 34)), (X.feeder_spacer(p), C(70, 70, 78)),
                (X.feeder_rotor(p, 0), C(235, 235, 228)), (X.feeder_cover(p), C(40, 40, 46)),
                (X.sensor_cap(p), C(60, 60, 66)), (servo_dummy(p, 0)[0], C(40, 90, 210))):
    items.append((feeder(wp), col, 1))
items.append((feeder(X.test_hopper(p)), C(140, 190, 235), 1))

# --- chute + servo 2
px, py, _ = PIV
items.append((X.box(16, 34, 92, px, py + 6, 5).edges("|Z").fillet(3), C(170, 170, 178), 1))     # post
items.append((X.box(12.2, 22.8, 22.7, px, py + 5.5, 97), C(40, 90, 210), 1))                  # SG90
funnel = X.cone(6, 13, 10, px, py, 122).cut(X.cone(4.6, 11.6, 10.02, px, py, 121.99))
items.append((funnel, C(230, 120, 40), 1))
L = 78
ch = X.box(L, 16, 9, L / 2, 0, 0).cut(X.box(L + 2, 12.4, 9, L / 2, 0, 1.6))
ch = ch.rotate((0, 0, 0), (0, 1, 0), 28).rotate((0, 0, 0), (0, 0, 1), 256.5).translate((px, py, 120))
items.append((ch, C(230, 120, 40), 1))

# --- bins (6 on an arc, 27 deg pitch) with candies
cols = [C(220, 40, 40), C(40, 170, 70), C(40, 90, 220), C(245, 205, 30), C(245, 130, 30), C(120, 85, 60)]
rng = np.random.default_rng(3)
for i in range(6):
    ang = 270 - 67.5 + i * 27
    bx, by = px + 84 * math.cos(math.radians(ang)), py + 84 * math.sin(math.radians(ang))
    b = X.box(34, 40, 40).cut(X.box(30, 36, 40, 0, 0, 2))
    rim = X.box(35, 41, 3, 0, 0, 40).cut(X.box(30, 36, 5, 0, 0, 39))
    rot = ang + 90
    items.append((b.rotate((0, 0, 0), (0, 0, 1), rot).translate((bx, by, 5)), C(225, 225, 230), 1))
    items.append((rim.rotate((0, 0, 0), (0, 0, 1), rot).translate((bx, by, 5)), cols[i], 1))
    for k in range(26):
        ox, oy = rng.uniform(-10, 10, 2)
        items.append((X.candy(p, bx + ox, by + oy, 7 + (k // 4) * 4.0 + rng.uniform(0, 1.5)), cols[i], 1))

# --- NUCLEO-L476RG on a tray under the feeder (roofed by the feeder plate)
ny = 75
items.append((X.box(90, 70, 3, 0, ny, 12).edges("|Z").fillet(3), C(170, 170, 178), 1))
for sx in (-1, 1):
    for sy in (-1, 1):
        items.append((X.cyl(3, 7, sx * 38, ny + sy * 28, 5), C(170, 170, 178), 1))
items.append((X.box(82.5, 70, 1.6, 0, ny, 18), C(245, 245, 240), 1))            # white NUCLEO PCB
for sy in (-1, 1):                                                              # morpho headers
    items.append((X.box(60, 5, 8.5, -5, ny + sy * 31, 19.6), C(20, 20, 20), 1))
items.append((X.box(8, 10, 4, 36, ny + 25, 19.6), C(190, 190, 195), 1))         # USB
items.append((X.box(20, 14, 9, -25, -70, 5), C(245, 245, 245), 1))              # mini breadboard

import tempfile, vtk
tmp = tempfile.mkdtemp()
ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1); ren.SetBackground2(0.86, 0.89, 0.94); ren.GradientBackgroundOn()
win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(1600, 1300); win.SetMultiSamples(8)
for n, (wp, col, al) in enumerate(items):
    fn = os.path.join(tmp, f"{n}.stl")
    cq.exporters.export(wp, fn, tolerance=0.08, angularTolerance=0.15)
    rd = vtk.vtkSTLReader(); rd.SetFileName(fn)
    nm = vtk.vtkPolyDataNormals(); nm.SetInputConnection(rd.GetOutputPort()); nm.SetFeatureAngle(35)
    mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(nm.GetOutputPort())
    ac = vtk.vtkActor(); ac.SetMapper(mp)
    pr = ac.GetProperty(); pr.SetColor(*col); pr.SetOpacity(al)
    pr.SetAmbient(0.25); pr.SetDiffuse(0.75); pr.SetSpecular(0.25); pr.SetSpecularPower(25)
    ren.AddActor(ac)
ren.UseDepthPeelingOn(); win.SetAlphaBitPlanes(1)
lk = vtk.vtkLightKit(); lk.AddLightsToRenderer(ren)
cam = ren.GetActiveCamera()
for (az, el, fn) in ((-35, 22, "concept_final_machine.png"), (145, 25, "concept_final_machine_view2.png"), (0, 70, "concept_final_machine_top.png")):
    cam.SetFocalPoint(0, 5, 118); cam.SetViewUp(0, 0, 1)
    r = 640
    cam.SetPosition(r * math.cos(math.radians(el)) * math.sin(math.radians(az)),
                    -r * math.cos(math.radians(el)) * math.cos(math.radians(az)),
                    118 + r * math.sin(math.radians(el)))
    cam.SetViewAngle(30); ren.ResetCameraClippingRange()
    win.Render()
    f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.Update()
    w = vtk.vtkPNGWriter(); w.SetFileName(os.path.join(OUT, fn)); w.SetInputConnection(f.GetOutputPort()); w.Write()
print("ok")
