"""Render the stirrer add-on on the feeder (VTK, offscreen)."""
import os, math, tempfile, vtk
import cadquery as cq
from params import P
import parts as X, stirrer as S
p = P(); d = p.d()
lx, ly, u, z = S.hopper_frame(p)
tmp = tempfile.mkdtemp()
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "drawings")
# candies resting in the funnel near the nozzle
cand = []
for i, (cx, cy, h) in enumerate([(4, 3, 9), (-1, -5, 12), (8, -3, 15), (13, 6, 19), (2, 9, 17)]):
    c = cq.Workplane("XY").add(cq.Solid.makeSphere(1.0)).val().scale(1)
    cand.append(S.place(p, cq.Workplane("XY").ellipse(5, 5).extrude(5.5).edges().fillet(2.0)
                        .rotate((0, 0, 0), (1, 0, 0), 25 * (i % 2)).translate((cx, cy, h))))
base = [(X.feeder_base(p), (0.75, 0.75, 0.75), 1.0), (X.feeder_spacer(p), (0.7, 0.7, 0.7), 1.0),
        (X.feeder_cover(p), (0.62, 0.62, 0.64), 1.0), (X.test_hopper(p), (0.55, 0.75, 0.95), 0.35),
        (S.place(p, S.stirrer_cap_local(p)), (0.95, 0.6, 0.2), 1.0),
        (S.place(p, S.servo3_envelope_local(p)), (0.15, 0.3, 0.85), 1.0)]
def render(fn, swing, pos, extra=()):
    items = base + [(S.place(p, S.stirrer_local(p), swing), (0.9, 0.15, 0.15), 1.0)] + \
            [(c, (0.95, 0.85, 0.1), 1.0) for c in cand] + list(extra)
    ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(1300, 1100)
    for n, (wp, col, al) in enumerate(items):
        f = os.path.join(tmp, f"{fn}{n}.stl"); cq.exporters.export(wp, f, tolerance=0.05)
        r = vtk.vtkSTLReader(); r.SetFileName(f)
        m = vtk.vtkPolyDataMapper(); m.SetInputConnection(r.GetOutputPort())
        a = vtk.vtkActor(); a.SetMapper(m); a.GetProperty().SetColor(*col); a.GetProperty().SetOpacity(al)
        ren.AddActor(a)
    c = ren.GetActiveCamera(); c.SetFocalPoint(lx, ly, z + 30); c.SetPosition(*pos); c.SetViewUp(0, 0, 1)
    ren.ResetCamera(); c.Zoom(1.5); win.Render()
    w2i = vtk.vtkWindowToImageFilter(); w2i.SetInput(win); w2i.Update()
    wr = vtk.vtkPNGWriter(); wr.SetFileName(os.path.join(OUT, fn)); wr.SetInputConnection(w2i.GetOutputPort()); wr.Write()
a = math.radians(u)
render("stirrer_on_feeder.png", 0, (lx + 160 * math.cos(a + 1.2), ly + 160 * math.sin(a + 1.2), z + 150))
render("stirrer_from_top.png", 30, (lx + 1, ly + 1, z + 300))
print("ok")
