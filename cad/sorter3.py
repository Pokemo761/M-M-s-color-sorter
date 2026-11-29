"""Phase 2, "stand" version: works under the EXISTING feeder test stand (no new frame).

Three printed parts sit on the table under the stand:
  30_chute      rotating chute on servo 2, directly under the feeder spout
  31_cup_tray   six small cups (R G B Y O Brown) + servo-2 holder + a corner stop
                that butts against the stand's -X wall, so the tray always lands
                in the same place under the spout.
Global frame = feeder frame (z = 0 top of the feeder base floor). Table = z -64.
RISE: if you put the stand on a book/box of height RISE, set it here and re-export:
the servo post and the cups get taller by RISE (more candy per cup).
"""
import math
import cadquery as cq
from params import P, polar
from parts import cyl, box, horn_recess_2d_solid, feeder_test_stand

p0 = P()
RISE = 0.0                                       # [USER] stand raised above the table
PX, PY = polar(p0.r_pocket, p0.ang_rel)          # pivot = spout axis
Z_TABLE = -p0.base_t - 6.0 - 4.0 - p0.stand_h - RISE   # -64 with the stand on the table
Z_SPOUT_BOT = -p0.base_t - 18.0

# ------------------------------------------------------------------ chute
CANDY_CLEAR = 7.5                                # [DES] candy (5.5) + 2 mm must clear the spout
ZF0 = Z_SPOUT_BOT - CANDY_CLEAR                  # floor top on the axis  (-29.5)
ROOF = 1.2                                       # [DES] material above the horn recess
ZH = ZF0 - p0.horn_recess_depth - ROOF           # recess opening (horn seat plane) on the axis
FLOOR_SLOPE = 25.0                               # [DES] candy slides at >= ~20 deg on PLA
L = 36.0                                         # [DES] axis -> trough end (horizontal)
FLOOR_END = 1.6                                  # [DES] floor thickness at the trough end
W_IN, WALL, HW = 14.0, 1.8, 6.0                  # [DES] trough inner width, wall, wall height
CUP_R = 12.5                                     # [DES] catch cup inner radius (spout ID 15.5)
Z_CUP_TOP = Z_SPOUT_BOT - 1.5
TF = math.tan(math.radians(FLOOR_SLOPE))
Z_END_UNDER = ZF0 - L * TF - FLOOR_END
U_SLOPE = math.degrees(math.atan((ZH - Z_END_UNDER) / L))   # underside slope (print bed plane)
HUB_R0, HUB_R1, HUB_REACH = 6.0, 3.6, 16.5
DOME_R = 6.6                                     # [DES] relief over the servo gear dome

# --------------------------------------------------------------- servo 2
Z_HORN2 = ZH + (p0.horn_recess_depth - p0.horn_top_below_ceiling)
Z_EAR2_TOP = Z_HORN2 - p0.servo_tab_to_horn_top
EAR_T = 2.5                                      # [EST]
Z_POST_TOP = Z_EAR2_TOP - EAR_T

# ------------------------------------------------------------------- cups
N, PITCH = 6, 27.0
ANG0 = -20.0                                     # [DES] first cup centre angle (keeps cups clear of the stand wall)
SECTOR_MID = ANG0 + PITCH * (N - 1) / 2
SERVO2_DIR = SECTOR_MID + 180.0                  # body points away from the cups -> never under the trough
CUP_R0, CUP_R1 = 26.0, 52.0                      # [DES]
CUP_WALL, CUP_DIV, CUP_FLOOR = 1.6, 1.2, 1.2
Z_CUP_RIM = Z_END_UNDER - 1.5
LABELS = ["R", "G", "B", "Y", "O", "BR"]

# stand -X wall (feeder_test_stand): x -60..-57, y -60..60
STAND_WALL_IN = -(p0.plate / 2 - 3.0)
STAND_WALL_END = p0.plate / 2


def cup_angle(i):
    return ANG0 + PITCH * i


def _half(z_axis, slope_deg, above):
    b = box(800, 800, 800, 0, 0, z_axis if above else z_axis - 800)
    return b.rotate((0, 0, z_axis), (0, 1, z_axis), slope_deg)


# ================================================================== chute
def chute_local():
    h, z0 = 200.0, -150.0
    def F(w, r):
        return cyl(r, h, 0, 0, z0).union(box(L + 30, w, h, (L + 30) / 2, 0, z0))
    end_cut = box(200, 400, 400, L + 100, 0, -200)
    outer = F(W_IN + 2 * WALL, CUP_R + WALL).cut(end_cut)
    inner = F(W_IN, CUP_R)
    under = _half(ZH, U_SLOPE, True)
    body = outer.intersect(under).intersect(_half(ZF0, FLOOR_SLOPE, False))
    walls = outer.cut(inner).intersect(under).intersect(_half(ZF0 + HW, FLOOR_SLOPE, False))
    ring = (cyl(CUP_R + WALL, h, 0, 0, z0).cut(cyl(CUP_R, h + 2, 0, 0, z0 - 1))
            .cut(box(40, W_IN, h + 4, 20, 0, z0 - 2)))
    cupwall = ring.intersect(under).intersect(box(800, 800, 400, 0, 0, Z_CUP_TOP - 400))
    hub = (cq.Workplane("XY").workplane(offset=ZH - 20)
           .placeSketch(cq.Sketch().push([(0, 0)]).circle(HUB_R0)
                        .push([(0, HUB_REACH), (0, -HUB_REACH)]).circle(HUB_R1).reset().hull())
           .extrude(20 + p0.horn_recess_depth + ROOF)).intersect(under)
    c = body.union(walls).union(cupwall).union(hub)
    c = c.cut(horn_recess_2d_solid(p0, 10 + p0.horn_recess_depth, p0.horn_fit).translate((0, 0, ZH - 10)))
    c = c.cut(cyl(DOME_R, 10.6, 0, 0, ZH - 10))     # gear dome relief (0.6 above the seat plane)
    return c


def chute(angle):
    return chute_local().rotate((0, 0, 0), (0, 0, 1), angle).translate((PX, PY, 0))


def chute_print():
    """Underside flat on the bed."""
    c = chute_local().rotate((0, 0, ZH), (0, 1, ZH), -U_SLOPE)
    bb = c.val().BoundingBox()
    return c.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


# ================================================================ cup tray
def _sector(r0, r1, a0, a1, h, z0):
    n = 40
    pts = [(r0 * math.cos(math.radians(a0 + (a1 - a0) * k / n)), r0 * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]
    pts += [(r1 * math.cos(math.radians(a1 - (a1 - a0) * k / n)), r1 * math.sin(math.radians(a1 - (a1 - a0) * k / n))) for k in range(n + 1)]
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(h)


def _servo_post_local():
    p = p0
    off = p.servo_body_l / 2 - p.servo_shaft_from_end
    blk_l = p.servo_tab_span + 6.0
    blk_w = p.servo_body_w + 2 * p.servo_clear + 7.0
    hpost = Z_POST_TOP - Z_TABLE
    post = box(blk_l, blk_w, hpost, off, 0, Z_TABLE)
    post = post.cut(box(p.servo_body_l + 2 * p.servo_clear, p.servo_body_w + 2 * p.servo_clear, hpost + 2, off, 0, Z_TABLE - 1))
    for sx in (-1, 1):
        hx = off + sx * p.servo_tab_hole_pitch / 2
        post = post.cut(cq.Workplane("XY").workplane(offset=Z_POST_TOP - 8.0).center(hx, 0)
                        .slot2D(1.6 + p.servo_pilot_d, p.servo_pilot_d).extrude(8.01))
    post = post.cut(box(8, 7, 10, off + p.servo_body_l / 2 + 2.5, 0, Z_TABLE - 0.01))   # cable exit
    return post


def cup_tray():
    a0, a1 = ANG0 - PITCH / 2, ANG0 + PITCH * (N - 0.5)
    hc = Z_CUP_RIM - Z_TABLE
    t = _sector(CUP_R0, CUP_R1, a0, a1, hc, Z_TABLE)
    rm = (CUP_R0 + CUP_R1) / 2
    for i in range(N):
        c0 = cup_angle(i) - PITCH / 2 + math.degrees((CUP_DIV / 2 if i else CUP_WALL) / rm)
        c1 = cup_angle(i) + PITCH / 2 - math.degrees((CUP_DIV / 2 if i < N - 1 else CUP_WALL) / rm)
        t = t.cut(_sector(CUP_R0 + CUP_WALL, CUP_R1 - CUP_WALL, c0, c1, hc, Z_TABLE + CUP_FLOOR))
        lab = (cq.Workplane("YZ").workplane(offset=CUP_R1 - 0.6)
               .center(0, Z_TABLE + hc * 0.5).text(LABELS[i], 7.5, 2.0, kind="bold"))
        t = t.cut(lab.rotate((0, 0, 0), (0, 0, 1), cup_angle(i)))
    # inner web (holds cups, post and stop together; lies flat on the table)
    web = _sector(8.0, CUP_R0 + 0.5, a0 + 4, a1 - 4, 2.0, Z_TABLE)
    t = t.union(web)
    post = _servo_post_local().rotate((0, 0, 0), (0, 0, 1), SERVO2_DIR)
    t = t.union(post)
    # servo body hole through the web
    off = p0.servo_body_l / 2 - p0.servo_shaft_from_end
    t = t.cut(box(p0.servo_body_l + 2 * p0.servo_clear, p0.servo_body_w + 2 * p0.servo_clear, 30, off, 0, Z_TABLE - 1)
              .rotate((0, 0, 0), (0, 0, 1), SERVO2_DIR))
    t = t.translate((PX, PY, 0))
    # corner stop against the stand's -X wall (inner face + end face)
    xi, ye = STAND_WALL_IN, STAND_WALL_END
    stop = box(4, 18, 8, xi + 2 + 0.3, ye - 9, Z_TABLE).union(box(12, 4, 8, xi - 1, ye + 2 + 0.3, Z_TABLE))
    arm = cq.Workplane("XY").workplane(offset=Z_TABLE).polyline(
        [(xi + 0.3, ye - 18), (xi + 4.3, ye - 18), (PX + CUP_R1 * math.cos(math.radians(a1 - 2)) + 1,
                                                  PY + CUP_R1 * math.sin(math.radians(a1 - 2)) - 6),
         (PX + CUP_R1 * math.cos(math.radians(a1 - 2)) - 3, PY + CUP_R1 * math.sin(math.radians(a1 - 2)))]).close().extrude(4)
    t = t.union(stop).union(arm)
    return t


def servo2_dummy():
    p = p0
    off = p.servo_body_l / 2 - p.servo_shaft_from_end
    zt = Z_EAR2_TOP
    body = box(p.servo_body_l, p.servo_body_w, 18.5 + 4.2, off, 0, zt - 18.5)
    tabs = box(p.servo_tab_span, p.servo_body_w, 2.5, off, 0, zt - 2.5)
    dome = cyl(p.servo_body_w / 2 - 0.2, Z_HORN2 - 1.8 - (zt + 4.2) - 0.3, 0, 0, zt + 4.2)
    return body.union(tabs).union(dome).rotate((0, 0, 0), (0, 0, 1), SERVO2_DIR).translate((PX, PY, 0))
