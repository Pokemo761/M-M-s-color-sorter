import math
from shapely.geometry import Polygon, Point, box as sbox
from shapely import affinity
from params import P, polar
import parts as X
import build as B

p = P(); d = p.d()
g = X.sensor_geom(p)
x0, x1, y0, y1 = g["hood_in"]; w = p.hood_wall
hood2d = sbox(x0 - w, y0 - w, x1 + w, y1 + w)
mx, my = polar(p.r_pocket, p.ang_meas)
plate = sbox(-p.plate/2 + 1, -p.plate/2 + 1, p.plate/2 - 1, p.plate/2 - 1)
lx, ly = polar(p.r_pocket, p.ang_load)
obst = [Point(lx, ly).buffer(p.hopper_out/2 + p.hopper_wall + 1.0)]          # hopper outlet + wall
obst += [Point(*X._hopper_screw(p, s)).buffer(5.5 + 0.5) for s in (-1, 1)]  # hopper flange screws
obst += [Point(x, y).buffer(3.5) for x, y in X.corners(p.corner_hole_off)]  # stack screw heads
hop = X.test_hopper(p)
res = []
for rot in range(0, 360, 5):
    poly = affinity.translate(affinity.rotate(hood2d, p.ang_meas + rot, origin=(0, 0)), mx, my)
    if not plate.contains(poly): continue
    clr = min(poly.distance(o) for o in obst)
    if clr <= 0.5: continue
    res.append((clr, rot))
res.sort(reverse=True)
print("2D candidates (clearance, rot):", res[:8])
for clr, rot in res[:6]:
    p.hood_rot = float(rot)
    hood_keep = X.in_frame(X._rect(g["hood_in"], d["z_cover_top"], 200, w + 1), mx, my, p.ang_meas + rot)
    v = B.inter(hop, hood_keep)
    print(rot, round(clr, 2), "hopper overlap", round(v, 3))
