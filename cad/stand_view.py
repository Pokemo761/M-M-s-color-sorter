"""Render the full sorter (feeder + stirrer + Phase 2) with VTK."""
import os, math, tempfile, vtk
import cadquery as cq
from params import P
import parts as X, stirrer as S, sorter3 as Q
from build import servo_dummy
p = P()
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "drawings")
C = lambda *c: tuple(v / 255 for v in c)
cols = [C(220, 40, 40), C(40, 170, 70), C(40, 90, 220), C(245, 205, 30), C(245, 130, 30), C(120, 85, 60)]
items = [(X.feeder_test_stand(p), C(185, 185, 192)), (Q.servo2_dummy(), C(40, 90, 210)), (Q.cup_tray(), C(235, 235, 235)),
         (X.feeder_base(p), C(150, 150, 155)), (X.feeder_spacer(p), C(130, 130, 136)),
         (X.feeder_rotor(p, 0), C(235, 235, 228)), (X.feeder_cover(p), C(110, 110, 116)),
         (X.sensor_cap(p), C(60, 60, 66)), (servo_dummy(p, 0)[0], C(40, 90, 210)),
         (X.test_hopper(p), C(140, 190, 235)), (S.place(p, S.stirrer_cap_local(p)), C(240, 150, 50)),
         (S.place(p, S.servo3_envelope_local(p)), C(40, 90, 210)),
         (Q.chute(Q.cup_angle(3)), C(230, 120, 40))]
import cadquery as _c
items += [(X.candy(p, Q.PX + 39 * math.cos(math.radians(Q.cup_angle(i))) + dx, Q.PY + 39 * math.sin(math.radians(Q.cup_angle(i))) + dy, Q.Z_TABLE + 1.2 + dz), cols[i]) for i in range(6) for dx, dy, dz in ((0, 0, 0), (4, -3, 0), (-3, 3, 5))]
tmp = tempfile.mkdtemp()
ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1); ren.SetBackground2(0.86, 0.89, 0.94); ren.GradientBackgroundOn()
win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(1500, 1250); win.SetMultiSamples(8)
for n, (wp, col) in enumerate(items):
    fn = os.path.join(tmp, f"{n}.stl"); cq.exporters.export(wp, fn, tolerance=0.08, angularTolerance=0.15)
    rd = vtk.vtkSTLReader(); rd.SetFileName(fn)
    nm = vtk.vtkPolyDataNormals(); nm.SetInputConnection(rd.GetOutputPort()); nm.SetFeatureAngle(35)
    mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(nm.GetOutputPort())
    ac = vtk.vtkActor(); ac.SetMapper(mp); pr = ac.GetProperty(); pr.SetColor(*col)
    pr.SetAmbient(0.25); pr.SetDiffuse(0.75); pr.SetSpecular(0.2)
    ren.AddActor(ac)
lk = vtk.vtkLightKit(); lk.AddLightsToRenderer(ren)
cam = ren.GetActiveCamera()
for az, el, fn in ((215, 28, "stand_full_machine.png"), (135, 12, "stand_chute_cups.png"), (150, 85, "stand_top.png")):
    fx, fy, fz = -10, 15, -30
    r = 430
    cam.SetFocalPoint(fx, fy, fz); cam.SetViewUp(0, 0, 1)
    cam.SetPosition(fx + r * math.cos(math.radians(el)) * math.cos(math.radians(az)),
                    fy + r * math.cos(math.radians(el)) * math.sin(math.radians(az)),
                    fz + r * math.sin(math.radians(el)))
    cam.SetViewAngle(30); ren.ResetCameraClippingRange(); win.Render()
    f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.Update()
    w = vtk.vtkPNGWriter(); w.SetFileName(os.path.join(OUT, fn)); w.SetInputConnection(f.GetOutputPort()); w.Write()
print("ok")
