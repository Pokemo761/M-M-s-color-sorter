"""Render the measured board sitting face-down in the fit-test carrier (VTK)."""
import os, math, tempfile, vtk
import cadquery as cq
from params import P
import parts as X
p = P(); d = P().d(); g = X.sensor_geom(p)
zb = d["z_board"]
bx0, bx1, by0, by1 = g["board"]; cx0, cx1, cy0, cy1 = g["conn"]
pcb = X._rect(g["board"], zb, p.sens_pcb_t)
conn = X._rect((cx0, cx1, cy0, cy1), zb - p.conn_h, p.conn_h)
chip = X.box(2.0, 2.0, 0.7, 0, 0, zb - 0.7)
led = X.cyl(1.4, 1.0, *g["led"], zb - 1.0)
items = [(X.sensor_carrier_local(p, test_fit=True), (0.25, 0.25, 0.28), 1.0),
         (pcb, (0.1, 0.35, 0.15), 0.35), (conn, (0.95, 0.95, 0.9), 1.0),
         (chip, (0.9, 0.2, 0.2), 1.0), (led, (1.0, 0.85, 0.2), 1.0)]
tmp = tempfile.mkdtemp()
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "drawings")
def render(fn, pos, up=(0, 0, 1)):
    ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(1200, 1000)
    for n, (wp, col, al) in enumerate(items):
        f = os.path.join(tmp, f"{n}.stl"); cq.exporters.export(wp, f, tolerance=0.03)
        r = vtk.vtkSTLReader(); r.SetFileName(f)
        m = vtk.vtkPolyDataMapper(); m.SetInputConnection(r.GetOutputPort())
        a = vtk.vtkActor(); a.SetMapper(m); a.GetProperty().SetColor(*col); a.GetProperty().SetOpacity(al)
        ren.AddActor(a)
    c = ren.GetActiveCamera(); c.SetFocalPoint(2.5, 11, 4); c.SetPosition(*pos); c.SetViewUp(*up)
    ren.ResetCamera(); c.Zoom(1.25); win.Render()
    w2i = vtk.vtkWindowToImageFilter(); w2i.SetInput(win); w2i.Update()
    wr = vtk.vtkPNGWriter(); wr.SetFileName(os.path.join(OUT, fn)); wr.SetInputConnection(w2i.GetOutputPort()); wr.Write()
render("sensor_fit_test_3d.png", (-60, -70, 80))
render("sensor_fit_test_from_below.png", (2.5, 11, -120), up=(0, 1, 0))
print("ok")
