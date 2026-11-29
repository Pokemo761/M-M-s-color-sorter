import os, math, tempfile, vtk
import cadquery as cq
import sorter3 as Q, chute_slide as CS
from PIL import Image, ImageDraw, ImageFont
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
OUT = "../drawings"
def render(wp, fn, az, el, col=(0.9,0.5,0.15)):
    tmp=tempfile.mkdtemp(); f=os.path.join(tmp,"a.stl"); cq.exporters.export(wp,f,tolerance=0.05,angularTolerance=0.1)
    ren=vtk.vtkRenderer(); ren.SetBackground(1,1,1)
    win=vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(800,650); win.SetMultiSamples(8)
    rd=vtk.vtkSTLReader(); rd.SetFileName(f); nm=vtk.vtkPolyDataNormals(); nm.SetInputConnection(rd.GetOutputPort()); nm.SetFeatureAngle(30)
    mp=vtk.vtkPolyDataMapper(); mp.SetInputConnection(nm.GetOutputPort()); ac=vtk.vtkActor(); ac.SetMapper(mp)
    pr=ac.GetProperty(); pr.SetColor(*col); pr.SetAmbient(.25); pr.SetDiffuse(.75); pr.SetSpecular(.25); ren.AddActor(ac)
    lk=vtk.vtkLightKit(); lk.AddLightsToRenderer(ren)
    cam=ren.GetActiveCamera(); fx,fy,fz=12,0,-38; r=120
    cam.SetFocalPoint(fx,fy,fz); cam.SetViewUp(0,0,1)
    cam.SetPosition(fx+r*math.cos(math.radians(el))*math.cos(math.radians(az)), fy+r*math.cos(math.radians(el))*math.sin(math.radians(az)), fz+r*math.sin(math.radians(el)))
    cam.SetViewAngle(30); ren.ResetCameraClippingRange(); win.Render()
    w2i=vtk.vtkWindowToImageFilter(); w2i.SetInput(win); w2i.Update(); wr=vtk.vtkPNGWriter(); wr.SetFileName(fn); wr.SetInputConnection(w2i.GetOutputPort()); wr.Write()
old=Q.chute_local(); new=CS.chute_local()
render(old,"/tmp/old.png",235,38,(0.75,0.75,0.78)); render(new,"/tmp/new.png",235,38)
a=Image.open("/tmp/old.png"); b=Image.open("/tmp/new.png")
im=Image.new("RGB",(1600,700),"white"); im.paste(a,(0,50)); im.paste(b,(800,50))
d=ImageDraw.Draw(im)
try: ft=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",22)
except: ft=None
d.text((40,10),"OLD 30_chute: flat floor, 25 deg, square shoulders",fill="black",font=ft)
d.text((840,10),"NEW 30b_chute_slide: U floor, 35->21 deg, smooth funnel",fill=(200,90,0),font=ft)
im.save(os.path.join(OUT,"chute_slide_compare.png"))
# centreline section
fig,ax=plt.subplots(figsize=(9,4))
xs=[i*0.25 for i in range(int(-12.5*4),int(33*4)+1)]
ax.plot(xs,[CS.zf(x) for x in xs],color="#d9640f",lw=2.5,label="new floor (slide curve)")
xo=[x for x in xs if x>=-12.5]
ax.plot(xo,[max(Q.ZF0-math.tan(math.radians(25))*x, Q.ZF0 if 0<=x<=Q.HUB_R0 else -99) for x in xo],"--",color="gray",lw=2,label="old floor (25°, with flat hub bump)")
ax.annotate("old: flat bump + step\nright where candy lands",xy=(4,Q.ZF0),xytext=(8,-26),fontsize=8,color="dimgray",arrowprops=dict(arrowstyle="->",color="gray"))
ax.axhline(Q.Z_CUP_RIM,color="k",lw=1,ls=":"); ax.text(20,Q.Z_CUP_RIM-1.5,"cup rim (unchanged)",fontsize=8)
ax.axhline(Q.Z_SPOUT_BOT,color="b",lw=1,ls=":"); ax.text(-12,Q.Z_SPOUT_BOT+0.5,"feeder spout bottom",fontsize=8,color="b")
ax.set_xlabel("distance from servo axis (mm)"); ax.set_ylabel("height (mm)"); ax.set_aspect("equal"); ax.grid(alpha=.3); ax.legend(fontsize=8)
ax.set_title("Chute floor along the centre line"); fig.tight_layout(); fig.savefig(os.path.join(OUT,"chute_slide_profile.png"),dpi=130)
