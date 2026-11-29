"""Phase 2: rotating chute (servo 2), six colour bins and the frame.

Global frame = feeder frame: origin on the feeder axis, z = 0 at the top of the feeder
base floor, angles CCW seen from the top. The chute pivots on a vertical axis directly
under the feeder's discharge spout.
"""
import math
import cadquery as cq
from params import P, polar
from parts import cyl, box, horn_recess_2d_solid

p0 = P()
PX, PY = polar(p0.r_pocket, p0.ang_rel)        # pivot = discharge spout axis
T30 = math.tan(math.radians(30))

# ------------------------------------------------------------------ chute
Z_SPOUT_BOT = -p0.base_t - 18.0                 # spout bottom (feeder_base: spout_len 18)
Z_CUP_TOP = Z_SPOUT_BOT - 3.0                   # [DES] 3 mm under the spout
ZF0 = -36.0                                     # [DES] trough floor top on the axis
SLOPE = 30.0                                    # [DES] trough slope
L = 60.0                                        # [DES] horizontal length axis -> trough end
W_IN, WALL, HW, FLOOR = 14.0, 2.0, 8.0, 2.0     # [DES] trough inner width, wall, wall height, floor
CUP_R = 12.5                                    # [DES] catch cup inner radius (spout ID 15.5)
ZH = ZF0 - L * T30 - FLOOR - 1.0                # chute underside = print bed plane
HUB_R0, HUB_R1, HUB_REACH, HUB_T = 6.0, 3.6, 16.5, 5.5

# ------------------------------------------------------------------- bins
N_BINS, PITCH = 6, 27.0                         # [DES] 6 bins, 27 deg apart (135 deg chute travel)
BIN_ANG0 = p0.ang_rel - PITCH * (N_BINS - 1) / 2  # first bin centre angle (global)
BIN_R0, BIN_R1 = 44.0, 80.0                     # [DES] bin inner / outer radius from the pivot
BIN_GAP_DEG = 1.5                               # [DES] angular gap between bins
BIN_WALL, BIN_FLOOR = 1.6, 1.6
Z_BIN_TOP = ZH - 2.0                            # 2 mm under the chute
BIN_H = 30.0                                    # [DES]
Z_PLATE_TOP = Z_BIN_TOP - BIN_H
PLATE_T = 3.0
POCKET = 1.2                                    # bin locating pocket depth in the plate
LABELS = ["R", "G", "B", "Y", "O", "BR"]        # firmware order: RED GREEN BLUE YELLOW ORANGE BROWN

# --------------------------------------------------------------- servo 2
Z_HORN2 = ZH + (p0.horn_recess_depth - p0.horn_top_below_ceiling)   # horn outer face
Z_EAR2_TOP = Z_HORN2 - p0.servo_tab_to_horn_top
EAR_T = 2.5                                      # [EST]
Z_POST_TOP = Z_EAR2_TOP - EAR_T
SERVO2_DIR = math.degrees(math.atan2(-PY, -PX))  # body points from the pivot toward the feeder centre

# ------------------------------------------------------------------ frame
WALL_T = 6.0
XW = p0.plate / 2 + 0.5                          # wall inner face (outside the feeder plate)
Z_WALL_TOP = 2.0                                 # lip 2 mm above the feeder base top (locates it)
Z_BOSS_BOT = -p0.base_t - 6.0
SHELF_T = 4.0


def bin_angle(i):
    return BIN_ANG0 + PITCH * i


# ================================================================ helpers
def _sloped(z_axis, above):
    """Half-space bounded by the plane through (pivot axis, z_axis) sloping down along local +X."""
    b = box(600, 600, 600, 0, 0, z_axis if above else z_axis - 600)
    return b.rotate((0, 0, z_axis), (0, 1, z_axis), SLOPE)


# ================================================================ chute
def chute_local():
    """Chute in pivot-local coords (+X = pointing direction), global z."""
    zlo, h = ZH, 120.0
    def F(w, r):        # footprint: cup disk + trough strip, extruded tall
        return (cyl(r, h, 0, 0, zlo - 1)
                .union(box(L + 20, w, h, (L + 20) / 2, 0, zlo - 1)))
    outer = F(W_IN + 2 * WALL, CUP_R + WALL)
    inner = F(W_IN, CUP_R)
    end_cut = box(200, 400, 400, L + 100, 0, -200)            # trough ends at x = L
    outer = outer.cut(end_cut)

    floor = outer.intersect(_sloped(ZF0, False)).intersect(_sloped(ZF0 - FLOOR, True))
    under = outer.intersect(_sloped(ZF0 - FLOOR + 0.01, False)).intersect(box(600, 600, 300, 0, 0, ZH))
    walls = outer.cut(inner).intersect(_sloped(ZF0 - FLOOR, True)).intersect(_sloped(ZF0 + HW, False))
    ring = (cyl(CUP_R + WALL, h, 0, 0, zlo - 1).cut(cyl(CUP_R, h + 2, 0, 0, zlo - 2))
            .cut(box(40, W_IN, h + 4, 20, 0, zlo - 2)))
    cupwall = ring.intersect(_sloped(ZF0 - FLOOR, True)).intersect(box(600, 600, 300, 0, 0, Z_CUP_TOP - 300))
    hub = (cq.Workplane("XY").workplane(offset=ZH)
           .placeSketch(cq.Sketch().push([(0, 0)]).circle(HUB_R0)
                        .push([(0, HUB_REACH), (0, -HUB_REACH)]).circle(HUB_R1).reset().hull())
           .extrude(HUB_T))
    c = floor.union(under).union(walls).union(cupwall).union(hub)
    # horn recess from the underside (same fit as the rotor), relief for the horn screw head
    c = c.cut(horn_recess_2d_solid(p0, p0.horn_recess_depth, p0.horn_fit).translate((0, 0, ZH - 0.01)))
    c = c.cut(cyl(3.2, p0.horn_recess_depth + 2.5, 0, 0, ZH - 0.01))
    c = c.cut(cyl(6.4, 0.6, 0, 0, ZH - 0.01))    # clearance over the servo gear dome
    return c


def chute(angle_global):
    return chute_local().rotate((0, 0, 0), (0, 0, 1), angle_global).translate((PX, PY, 0))


# ================================================================== bins
def _sector(r0, r1, half_deg, h, z0, a_deg):
    n = 24
    pts = [(r0 * math.cos(math.radians(t)), r0 * math.sin(math.radians(t)))
           for t in [-half_deg + 2 * half_deg * k / n for k in range(n + 1)]]
    pts += [(r1 * math.cos(math.radians(t)), r1 * math.sin(math.radians(t)))
            for t in [half_deg - 2 * half_deg * k / n for k in range(n + 1)]]
    s = cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(h)
    return s.rotate((0, 0, 0), (0, 0, 1), a_deg)


def bin_local(i):
    """Bin i centred on +X of the pivot, global z."""
    half = PITCH / 2 - BIN_GAP_DEG / 2
    b = _sector(BIN_R0, BIN_R1, half, BIN_H, Z_PLATE_TOP, 0)
    # inner cavity: walls of constant thickness (angle shrink at mid radius)
    rm = (BIN_R0 + BIN_R1) / 2
    dh = math.degrees(BIN_WALL / rm)
    b = b.cut(_sector(BIN_R0 + BIN_WALL, BIN_R1 - BIN_WALL, half - dh, BIN_H, Z_PLATE_TOP + BIN_FLOOR, 0))
    # label engraved on the outer wall
    txt = (cq.Workplane("YZ").workplane(offset=BIN_R1 - 0.7)
           .center(0, Z_PLATE_TOP + BIN_H * 0.55).text(LABELS[i], 11, 2.0, kind="bold"))
    b = b.cut(txt)
    return b


def bin_(i):
    return bin_local(i).rotate((0, 0, 0), (0, 0, 1), bin_angle(i)).translate((PX, PY, 0))


# ================================================================= frame
def _servo2_local():
    """Servo-2 post in pivot-local coords, body along +X."""
    p = p0
    off = p.servo_body_l / 2 - p.servo_shaft_from_end
    blk_l = p.servo_tab_span + 6.0
    blk_w = p.servo_body_w + 2 * p.servo_clear + 8.0
    h = Z_POST_TOP - Z_PLATE_TOP
    post = box(blk_l, blk_w, h, off, 0, Z_PLATE_TOP)
    post = post.cut(box(p.servo_body_l + 2 * p.servo_clear, p.servo_body_w + 2 * p.servo_clear,
                        h + 2, off, 0, Z_PLATE_TOP + 0.01))
    for sx in (-1, 1):
        hx = off + sx * p.servo_tab_hole_pitch / 2
        post = post.cut(cq.Workplane("XY").workplane(offset=Z_POST_TOP - 8.0).center(hx, 0)
                        .slot2D(1.6 + p.servo_pilot_d, p.servo_pilot_d).extrude(8.01))
    # cable exit slot on the far end
    post = post.cut(box(6, 7, 9, off + p.servo_body_l / 2 + 2.0, 0, Z_PLATE_TOP + 0.01))
    return post


def servo2_dummy(angle_horn=0.0):
    p = p0
    off = p.servo_body_l / 2 - p.servo_shaft_from_end
    zt = Z_EAR2_TOP
    body = box(p.servo_body_l, p.servo_body_w, 18.5 + 4.2, off, 0, zt - 18.5)
    tabs = box(p.servo_tab_span, p.servo_body_w, 2.5, off, 0, zt - 2.5)
    dome = cyl(p.servo_body_w / 2 - 0.2, Z_HORN2 - 1.8 - (zt + 4.2) - 0.3, 0, 0, zt + 4.2)
    s = body.union(tabs).union(dome)
    s = s.rotate((0, 0, 0), (0, 0, 1), SERVO2_DIR).translate((PX, PY, 0))
    return s


def _plate_outline():
    from shapely.geometry import MultiPoint
    pts = []
    for k in range(0, 61):
        a = math.radians(BIN_ANG0 - PITCH / 2 - 3 + (PITCH * N_BINS + 6) * k / 60)
        pts.append((PX + (BIN_R1 + 3) * math.cos(a), PY + (BIN_R1 + 3) * math.sin(a)))
    e = XW + WALL_T
    pts += [(e, -e), (e, 42), (-42, -e)]
    a = math.radians(SERVO2_DIR)
    for d in (30, -16):
        for s in (-12, 12):
            pts.append((PX + d * math.cos(a) - s * math.sin(a), PY + d * math.sin(a) + s * math.cos(a)))
    hull = MultiPoint(pts).convex_hull.buffer(-4).buffer(4)   # rounded corners
    return list(hull.exterior.coords)[:-1]


def frame():
    poly = _plate_outline()
    f = cq.Workplane("XY").workplane(offset=Z_PLATE_TOP - PLATE_T).polyline(poly).close().extrude(PLATE_T)
    # bin pockets
    half = PITCH / 2 - BIN_GAP_DEG / 2
    for i in range(N_BINS):
        pk = _sector(BIN_R0 - 0.4, BIN_R1 + 0.4, half + math.degrees(0.4 / BIN_R0), POCKET + 1,
                     Z_PLATE_TOP - POCKET, bin_angle(i)).translate((PX, PY, 0))
        f = f.cut(pk)
    # L-shaped tower (+X wall and -Y wall), outside the feeder plate
    e = XW + WALL_T
    h = Z_WALL_TOP - Z_PLATE_TOP
    wx = box(WALL_T, 40 + e, h, XW + WALL_T / 2, (40 - e) / 2, Z_PLATE_TOP - 0.01)
    wy = box(40 + e, WALL_T, h, (e - 40) / 2, -(XW + WALL_T / 2), Z_PLATE_TOP - 0.01)
    f = f.union(wx).union(wy)
    # lightening / cable windows in both walls (below the shelf gussets)
    zw0, zw1 = Z_PLATE_TOP + 10.0, Z_BOSS_BOT - SHELF_T - (XW - (p0.stand_boss_off - 6.0)) - 4.0
    f = f.cut(box(WALL_T + 2, 70, zw1 - zw0, XW + WALL_T / 2, -12, zw0).edges("|X").fillet(8))
    f = f.cut(box(70, WALL_T + 2, zw1 - zw0, 8, -(XW + WALL_T / 2), zw0).edges("|Y").fillet(8))
    # lightening hole in the plate under the feeder (away from bins and servo 2)
    f = f.cut(cyl(22, PLATE_T + 2, 26, -26, Z_PLATE_TOP - PLATE_T - 1))
    # shelves under the two frame bosses (M3 from below) and pads on the far side
    so = p0.stand_boss_off
    def shelf(cx, cy, along_x, ztop, hole):
        lx = XW - (so - 6.0)
        if along_x:   # shelf on the +X wall, sticking in toward -X
            s = box(lx, 12, SHELF_T + (ztop - Z_BOSS_BOT), XW - lx / 2, cy, Z_BOSS_BOT - SHELF_T)
            g = (cq.Workplane("XZ").polyline([(XW, Z_BOSS_BOT - SHELF_T), (XW - lx, Z_BOSS_BOT - SHELF_T),
                                              (XW, Z_BOSS_BOT - SHELF_T - lx)]).close()
                 .extrude(5).translate((0, cy + 2.5, 0)))
        else:         # shelf on the -Y wall, sticking in toward +Y
            s = box(12, lx, SHELF_T + (ztop - Z_BOSS_BOT), cx, -XW + lx / 2, Z_BOSS_BOT - SHELF_T)
            g = (cq.Workplane("YZ").polyline([(-XW, Z_BOSS_BOT - SHELF_T), (-XW + lx, Z_BOSS_BOT - SHELF_T),
                                              (-XW, Z_BOSS_BOT - SHELF_T - lx)]).close()
                 .extrude(5).translate((cx - 2.5, 0, 0)))
        s = s.union(g)
        if hole:
            s = s.cut(cyl(p0.m3_clear / 2, 40, cx, cy, Z_BOSS_BOT - SHELF_T - 20))
        return s
    f = f.union(shelf(so, 0, True, Z_BOSS_BOT, True))
    f = f.union(shelf(so, 30, True, -p0.base_t, False))
    f = f.union(shelf(0, -so, False, Z_BOSS_BOT, True))
    f = f.union(shelf(-30, -so, False, -p0.base_t, False))
    # servo-2 post
    f = f.union(_servo2_local().rotate((0, 0, 0), (0, 0, 1), SERVO2_DIR).translate((PX, PY, 0)))
    return f
