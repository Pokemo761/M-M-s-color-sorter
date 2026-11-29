"""30b_chute_slide: "playground slide" replacement for 30_chute.

Same servo-2 hub, horn recess, pivot and height as 30_chute, so the cup tray,
servo post and CHUTE_US_INIT values stay unchanged. Only the candy path changes:
  * curved floor: steeper at the top (35 deg) to get every candy moving,
    easing to 21 deg at the exit (like a kids' slide), same total drop
  * U-shaped (rounded) floor: candy always centres itself, no flat corners
  * smooth funnel: the round catch cup tapers into the trough with no square
    shoulders where candy could park
"""
import math
import cadquery as cq
import sorter3 as s3
from sorter3 import p0, ZF0 as ZF0_OLD, ZH, Z_CUP_TOP, Z_CUP_RIM, HUB_R0, HUB_R1, HUB_REACH, DOME_R, ROOF, CUP_R
from parts import cyl, box, horn_recess_2d_solid

ZF0 = ZF0_OLD + 1.3                         # [DES] floor 1.3 mm higher on the axis (still 6.2 mm under the spout > 5.5 candy)
RECESS_D = p0.horn_recess_depth - 0.8      # [DES] 2.4: horn top was 1.0 below the ceiling, now 0.2 -> floor can stay above it
L = 33.0                                   # [DES] axis -> exit (lands mid-cup, cups span r 26..52)
S0 = math.tan(math.radians(35.0))          # [DES] slope at the top
S1 = math.tan(math.radians(21.0))           # [DES] slope at the exit
W_IN, WALL = 14.0, 1.8
TAPER_X = 14.0                             # catch cup (R 12.5) tapers to the trough over this length
U_DEPTH = 5.5                              # [DES] depth of the rounded floor below the side edge
WALL_UP = 10.0                             # wall top above the floor centreline
FLOOR_END = 1.6
Z_EXIT = ZF0 - L * (S0 + S1) / 2           # floor centreline at the exit
Z_END_UNDER = Z_EXIT - FLOOR_END
assert Z_END_UNDER >= Z_CUP_RIM + 1.5 - 1e-6, (Z_END_UNDER, Z_CUP_RIM)
U_SLOPE = math.degrees(math.atan((ZH - Z_END_UNDER) / L))


def zf(x):
    """Floor centreline height."""
    if x <= 0:                                  # funnel back wall, kept under the spout
        return min(ZF0 + S0 * (-x), Z_CUP_TOP - 0.5)
    x = min(x, L)
    return ZF0 - (S0 * x - (S0 - S1) * x * x / (2 * L))


def half_w(x):
    """Inner half-width of the outline (catch circle -> tangent taper -> trough)."""
    r1, r2 = CUP_R, W_IN / 2
    if x <= 0:
        return math.sqrt(max(r1 * r1 - x * x, 0.0))
    if x >= TAPER_X:
        return r2
    # hull of circle R at 0 and circle r2 at TAPER_X: straight tangent
    d = TAPER_X
    sa = (r1 - r2) / d
    ca = math.sqrt(1 - sa * sa)
    xt1, yt1 = r1 * sa, r1 * ca                  # tangent point on big circle
    xt2, yt2 = d + r2 * sa, r2 * ca
    if x <= xt1:
        return math.sqrt(r1 * r1 - x * x)
    if x >= xt2:
        return math.sqrt(max(r2 * r2 - (x - d) ** 2, 0)) if x <= d else r2
    return yt1 + (yt2 - yt1) * (x - xt1) / (xt2 - xt1)


def _ring_hw(x, extra):
    r = CUP_R + extra
    if x <= 0:
        return math.sqrt(max(r * r - x * x, 0.0))
    return half_w(x) + extra


def outline_solid(extra, z0=-150.0, h=200.0):
    xs = [-(CUP_R + extra)] + [i * 0.25 for i in range(int(-(CUP_R + extra) * 4) + 1, int((L + 20) * 4) + 1)]
    top = [(x, _ring_hw(x, extra)) for x in xs]
    pts = top + [(x, -y) for x, y in reversed(top)][1:-1]
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(h)


def cavity():
    """Swept U: loft through YZ cross-sections along x."""
    xs = [-CUP_R - 2] + [-12, -9, -6, -3, 0, 2, 4, 6, 8, 10, 12, 14, 17, 21, 25, 29, 33, 37, 45]
    wires = []
    for x in xs:
        hw = max(half_w(x), W_IN / 2) + 0.4      # cut slightly wider; the outline trims it
        z0 = zf(x)
        n = 24
        pts = []
        for k in range(n + 1):
            t = -1 + 2 * k / n
            y = hw * t
            pts.append((y, z0 + U_DEPTH * (1 - math.sqrt(max(1 - t * t, 0)))))
        pts = [(hw, z0 + 60)] + pts[::-1] + [(-hw, z0 + 60)]
        # pts currently: top-right, right..left along U, top-left
        pts3 = [cq.Vector(x, y, z) for (y, z) in pts]
        wires.append(cq.Wire.makePolygon(pts3, close=True))
    solid = cq.Solid.makeLoft(wires, ruled=True)
    return cq.Workplane("XY").add(solid)


def _half(z_axis, slope_deg, above):
    b = box(800, 800, 800, 0, 0, z_axis if above else z_axis - 800)
    return b.rotate((0, 0, z_axis), (0, 1, z_axis), slope_deg)


def wall_top():
    """Solid below the wall-top surface (floor + WALL_UP), capped at the spout clearance."""
    xs = [-40, -CUP_R - 3] + [i * 1.0 for i in range(-12, int(L) + 25)]
    pts = [(x, zf(x) + WALL_UP) for x in xs]
    pts = [(x, min(z, Z_CUP_TOP)) for x, z in pts]
    poly = [(-40, -200)] + pts + [(xs[-1], -200)]
    return cq.Workplane("XZ").polyline(poly).close().extrude(50, both=True)


def chute_local():
    under = _half(ZH, U_SLOPE, True)
    end_cut = box(200, 400, 400, L + 100, 0, -200)
    outer = outline_solid(WALL).cut(end_cut)
    inner = outline_solid(0.0)
    body = outer.intersect(under).intersect(wall_top())
    cav = cavity().intersect(inner)
    hub = (cq.Workplane("XY").workplane(offset=ZH - 20)
           .placeSketch(cq.Sketch().push([(0, 0)]).circle(HUB_R0)
                        .push([(0, HUB_REACH), (0, -HUB_REACH)]).circle(HUB_R1).reset().hull())
           .extrude(20 + 30)).intersect(under)
    ears = hub.intersect(box(100, 100, 100, 0, 0, ZH + RECESS_D + ROOF - 100))   # arms outside the funnel: low
    fill = hub.intersect(outline_solid(WALL)).intersect(wall_top())             # inside: up to the floor
    c = body.union(ears).union(fill).cut(cav)                 # hub never pokes up through the floor (no ledge)
    c = c.cut(horn_recess_2d_solid(p0, 10 + RECESS_D, p0.horn_fit).translate((0, 0, ZH - 10)))
    c = c.cut(cyl(DOME_R, 10.6, 0, 0, ZH - 10))
    return c


def chute(angle):
    return chute_local().rotate((0, 0, 0), (0, 0, 1), angle).translate((s3.PX, s3.PY, 0))


def chute_print():
    c = chute_local().rotate((0, 0, ZH), (0, 1, ZH), -U_SLOPE)
    bb = c.val().BoundingBox()
    return c.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


if __name__ == "__main__":
    print("Z_EXIT", round(Z_EXIT, 2), "under", round(Z_END_UNDER, 2), "rim", round(Z_CUP_RIM, 2), "U_SLOPE", round(U_SLOPE, 2))
    for x in [0, 5, 10, 15, 20, 25, 30, 33]:
        u = ZH - (ZH - Z_END_UNDER) * x / L
        print(f"x={x:4.1f} floor={zf(x):7.2f} under={u:7.2f} thick={zf(x)-u:5.2f} hw={half_w(x):5.2f}")
