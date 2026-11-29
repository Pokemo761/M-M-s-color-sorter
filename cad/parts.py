"""
parts.py -- CadQuery geometry for the feeder calibration prototype.

Each function returns a cq.Workplane solid in ASSEMBLY coordinates
(feeder axis = Z, z = 0 at the floor top surface), so the same solids are
used for interference checks. build.py re-orients them for printing.
"""
import math
import cadquery as cq
from params import P, polar


# ----------------------------------------------------------------- helpers
def cyl(r, h, x=0.0, y=0.0, z0=0.0):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(r).extrude(h)


def box(lx, ly, h, x=0.0, y=0.0, z0=0.0, rot=0.0):
    b = cq.Workplane("XY").box(lx, ly, h, centered=(True, True, False)).translate((0, 0, z0))
    if rot:
        b = b.rotate((0, 0, 0), (0, 0, 1), rot)
    return b.translate((x, y, 0))


def cone(r_bot, r_top, h, x=0.0, y=0.0, z0=0.0):
    s = cq.Solid.makeCone(r_bot, r_top, h, pnt=cq.Vector(x, y, z0), dir=cq.Vector(0, 0, 1))
    return cq.Workplane("XY").add(s)


def hex_prism(af, h, x=0.0, y=0.0, z0=0.0):
    return (cq.Workplane("XY").workplane(offset=z0).center(x, y)
            .polygon(6, af / math.cos(math.radians(30))).extrude(h))


def corners(off):
    return [(sx * off, sy * off) for sx in (-1, 1) for sy in (-1, 1)]


def in_frame(local_wp, x, y, deg, z=0.0):
    """Rotate a solid built in a local frame about Z then move it."""
    return local_wp.rotate((0, 0, 0), (0, 0, 1), deg).translate((x, y, z))


# ---------------------------------------------------------- calibration aids
def candy_gauge(p: P):
    """Go/no-go plate: holes measure DIAMETER (candy passes lying flat),
    slots measure THICKNESS (candy passes standing on edge)."""
    t = 2.0
    g = box(118, 44, t).edges("|Z").fillet(3)
    holes = [8.0, 8.5, 9.0, 9.5, 10.0, 10.5, 11.0]
    slots = [4.0, 4.5, 5.0, 5.5, 6.0, 6.5, 7.0]
    pitch = 15.5
    x0 = -pitch * 3
    for i, dh in enumerate(holes):
        g = g.cut(cyl(dh / 2, t + 2, x0 + i * pitch, 10, -1))
        # tick marks: i+1 small dots above each hole so the size can be read off the table
        for k in range(i + 1):
            g = g.cut(cyl(0.6, 0.6, x0 + i * pitch - 4.5 + k * 1.5, 19.0, t - 0.6))
    for i, ws in enumerate(slots):
        g = g.cut(box(ws, 14, t + 2, x0 + i * pitch, -10, -1).edges("|Z").fillet(min(ws / 2 - 0.01, 1.5)))
    # small notch marks the "smallest" end
    g = g.cut(box(4, 4, t + 2, -59, 0, -1, 45))
    return g


def horn_recess_2d_solid(p: P, depth, fit):
    """Tapered double-arm horn outline extruded `depth` (centered on origin, arms along +/-Y)."""
    hub = p.horn_hub_d + fit
    tip = p.horn_tip_w + fit
    reach = p.horn_len / 2 - p.horn_tip_w / 2 + 1.0  # extend 1 mm past nominal tip
    s = (cq.Sketch()
         .push([(0, 0)]).circle(hub / 2)
         .push([(0, reach), (0, -reach)]).circle(tip / 2)
         .reset().hull())
    return cq.Workplane("XY").placeSketch(s).extrude(depth)


def horn_fit_coupon(p: P, fits=None):
    """One recess per fit value, left -> right; 1, 2, 3... dots mark them."""
    fits = fits or [p.horn_fit - 0.1, p.horn_fit + 0.1]
    t = p.horn_recess_depth + 1.0
    pitch = 42
    n = len(fits)
    c = box(pitch * n + 2, 46, t).edges("|Z").fillet(3)
    for i, fit in enumerate(fits):
        x = (i - (n - 1) / 2) * pitch
        c = c.cut(horn_recess_2d_solid(p, p.horn_recess_depth, fit).translate((x, 0, 1.0)))
        c = c.cut(cyl(2.0, t + 2, x, 0, -1))
        for k in range(i + 1):
            c = c.cut(cyl(1.0, 0.6, x + (k - i / 2) * 3.2, 20, t - 0.6))
    return c


# --------------------------------------------------------------- feeder base
def feeder_base(p: P):
    d = p.d()
    S, bt = p.plate, p.base_t
    b = box(S, S, bt, z0=-bt).edges("|Z").fillet(5)

    # servo block (hangs under the floor)
    off = p.servo_body_l / 2 - p.servo_shaft_from_end         # body centre from shaft
    blk_t = d["servo_block_t"]
    blk_l = p.servo_tab_span + 6.0
    blk_w = p.servo_body_w + 2 * p.servo_clear + 8.0
    local = box(blk_l, blk_w, blk_t, off, 0, d["z_tab_top"])
    local = local.cut(box(p.servo_body_l + 2 * p.servo_clear, p.servo_body_w + 2 * p.servo_clear,
                          blk_t + 2, off, 0, d["z_tab_top"] - 1))
    for sx in (-1, 1):
        hx = off + sx * p.servo_tab_hole_pitch / 2
        # slotted pilot: +/-0.8 mm along the servo axis absorbs clone variation
        pil = (cq.Workplane("XY").workplane(offset=d["z_tab_top"] - 0.01).center(hx, 0)
               .slot2D(1.6 + p.servo_pilot_d, p.servo_pilot_d).extrude(6.0))
        local = local.cut(pil)
    b = b.union(local.rotate((0, 0, 0), (0, 0, 1), p.servo_axis_deg))

    # centre hole for the horn sweep
    b = b.cut(cyl(d["floor_hole_r"], bt + 2, z0=-bt - 1))

    # discharge hole + spout at the release station
    rx, ry = polar(p.r_pocket, p.ang_rel)
    dr = d["discharge_d"] / 2
    spout_len = 18.0
    b = b.union(cyl(dr + 2.5, spout_len, rx, ry, -bt - spout_len))
    b = b.cut(cyl(dr, bt + 1, rx, ry, -bt - 0.5))
    b = b.cut(cyl(dr + 0.5, spout_len + 0.01, rx, ry, -bt - spout_len - 0.005))
    b = b.cut(cone(dr + 0.6, dr, 0.6, rx, ry, -0.6 + 0.0001).translate((0, 0, 0)))   # edge break at floor top

    # M3 stack screws: clearance + hex nut traps on the underside
    for x, y in corners(p.corner_hole_off):
        b = b.cut(cyl(p.m3_clear / 2, bt + 2, x, y, -bt - 1))
        b = b.cut(hex_prism(p.m3_nut_af + p.nut_fit, p.m3_nut_t + 0.2, x, y, -bt - 0.01))

    # bosses for the test stand / final frame (M3 self-tap from below)
    so = p.stand_boss_off
    for x, y in ((so, 0), (-so, 0), (0, so), (0, -so)):
        b = b.union(cyl(4.5, 6.0, x, y, -bt - 6.0))
        b = b.cut(cyl(p.m3_pilot / 2, 9.0, x, y, -bt - 6.0 - 0.01))
    return b


def feeder_spacer(p: P):
    d = p.d()
    S, h = p.plate, d["spacer_t"]
    s = box(S, S, h).edges("|Z").fillet(5)
    s = s.cut(cyl(d["spacer_bore_r"], h + 2, z0=-1))
    for x, y in corners(p.corner_hole_off):
        s = s.cut(cyl(p.m3_clear / 2, h + 2, x, y, -1))
    for sy in (-1, 1):
        hx, hy = _hopper_screw(p, sy)
        s = s.cut(cyl(p.m3_pilot / 2, h + 2, hx, hy, -1))
    return s


def _hopper_screw(p, sy):
    lx, ly = polar(p.r_pocket, p.ang_load)
    a = math.radians(p.ang_load)
    ux, uy = math.cos(a), math.sin(a)
    vx, vy = -uy, ux
    r = p.hopper_screw_r - p.r_pocket
    return (lx + ux * r + vx * sy * p.hopper_screw_dy, ly + uy * r + vy * sy * p.hopper_screw_dy)


# -------------------------------------------------------------------- rotor
def feeder_rotor(p: P, angle=0.0):
    d = p.d()
    t = d["rotor_t"]
    r = cyl(d["rotor_r"], t)
    r = r.edges(">Z or <Z").chamfer(0.5)
    px, py = polar(p.r_pocket, 0.0)
    r = r.cut(cyl(p.insert_od / 2 + p.insert_fit, t + 2, px, py, -1))
    r = r.cut(cyl(p.insert_flange_od / 2 + p.insert_fit, p.insert_flange_t + 0.1, px, py, -0.01))
    # horn pocket in the underside (arms along +/-Y, i.e. perpendicular to the pocket)
    r = r.cut(horn_recess_2d_solid(p, p.horn_recess_depth, p.horn_fit).translate((0, 0, -0.01)))
    # two lift holes (hook with an M2 hex key to pull the rotor out)
    for sx in (-1, 1):
        r = r.cut(cyl(2.5, t + 2, sx * 12.0, 0, -1))
    return r.rotate((0, 0, 0), (0, 0, 1), angle)


def pocket_insert(p: P, pocket_d, angle=0.0):
    d = p.d()
    h = d["rotor_t"] - 0.1      # 0.1 below rotor top so it can never lift the rotor
    ins = cyl(p.insert_od / 2, h).union(cyl(p.insert_flange_od / 2, p.insert_flange_t))
    ins = ins.cut(cyl(pocket_d / 2, h + 2, z0=-1))
    ins = ins.faces(">Z").edges().chamfer(0.4)
    ins = ins.faces("<Z").edges().chamfer(0.3)
    px, py = polar(p.r_pocket, 0.0)
    return ins.translate((px, py, 0)).rotate((0, 0, 0), (0, 0, 1), angle)


# -------------------------------------------------------------------- cover
def feeder_cover(p: P):
    d = p.d()
    S, ct, z0 = p.plate, p.cover_t, d["z_cover_bot"]
    ztop = d["z_cover_top"]
    c = box(S, S, ct, z0=z0).edges("|Z").fillet(5)

    # hood (integral, light-tight); sensor frame origin sits exactly over the window
    mx, my, ha = _meas_frame(p)
    c = c.union(in_frame(hood_local(p, ztop), mx, my, ha))

    # screw holes
    for x, y in corners(p.corner_hole_off):
        c = c.cut(cyl(p.m3_clear / 2, ct + 2, x, y, z0 - 1))
    for sy in (-1, 1):
        hx, hy = _hopper_screw(p, sy)
        c = c.cut(cyl(p.m3_clear / 2, ct + 2, hx, hy, z0 - 1))

    # inlet at the load station: funnel (wide at top) so a protruding candy is cammed UP, never sheared
    lx, ly = polar(p.r_pocket, p.ang_load)
    ri = d["inlet_d"] / 2
    c = c.cut(cyl(ri, ct + 2, lx, ly, z0 - 1))
    c = c.cut(cone(ri, p.hopper_out / 2 + 0.5, ct - 1.5, lx, ly, z0 + 1.5))
    c = c.cut(cyl(p.hopper_out / 2 + 0.5, 0.5, lx, ly, ztop - 0.01))

    # measurement window + illumination countersink
    rw = d["win_d"] / 2
    c = c.cut(cyl(rw, ct + 2, mx, my, z0 - 1))
    c = c.cut(cone(rw, rw + 3.0, 3.0, mx, my, ztop - 3.0 + 0.001))
    return c


# ------------------------------------------------------------ sensor parts
# Carrier frame: seen from ABOVE, board lies FACE-DOWN, origin = optical sensor
# centre, +y = toward the connector / cable. Face-down mirrors the measured X:
#     x_c = sens_x - X_board ,  y_c = Y_board - sens_y
def sensor_geom(p: P):
    d = p.d()
    g = {}
    f, w = p.sens_fit, p.carrier_wall
    bx0, bx1 = p.sens_x - p.sens_w, p.sens_x                  # board outline (x)
    by0, by1 = -p.sens_y, p.sens_l - p.sens_y                 # board outline (y)
    g["board"] = (bx0, bx1, by0, by1)
    g["led"] = (p.sens_x - p.led_x, p.led_y - p.sens_y)
    g["conn"] = (p.sens_x - p.conn_x1, p.sens_x - p.conn_x0, p.conn_y0 - p.sens_y, by1)
    g["pocket"] = (bx0 - f, bx1 + f, by0 - f, by1 + f)
    snout_r = p.aperture_d / 2 + 1.2
    g["outer"] = (bx0 - f - w, bx1 + f + w, min(by0 - f - w, -snout_r - 0.6), by1 + f + w)
    ox0, ox1, oy0, oy1 = g["outer"]
    g["screws"] = [(ox0 - p.ear / 2, 4.0), (ox1 + p.ear / 2, 22.0)]
    g["carrier_bb"] = (ox0 - p.ear, ox1 + p.ear, oy0, oy1)
    hf = p.hood_fit
    g["hood_in"] = (ox0 - p.ear - hf, ox1 + p.ear + hf, oy0 - hf, oy1 + p.cable_space)
    cx0, cx1 = g["conn"][0] - p.conn_clear, g["conn"][1] + p.conn_clear
    g["cable_slot"] = ((cx0 + cx1) / 2, oy1 + p.cable_space / 2)
    return g


def _rect(r, z0, h, grow=0.0):
    x0, x1, y0, y1 = r
    return box(x1 - x0 + 2 * grow, y1 - y0 + 2 * grow, h, (x0 + x1) / 2, (y0 + y1) / 2, z0)


def sensor_carrier_local(p: P, test_fit=False):
    d = p.d()
    g = sensor_geom(p)
    zb = d["z_board"]
    H = zb + 1.0 if test_fit else d["carrier_h"]
    c = _rect(g["outer"], 0, H)
    c = c.cut(_rect(g["pocket"], p.carrier_floor, H + 1))
    px0, px1, py0, py1 = g["pocket"]
    bx0, bx1, by0, by1 = g["board"]
    # two rails under the long board edges only (keeps optics + connector free)
    for x0, x1 in ((px0, bx0 + p.rail_w), (bx1 - p.rail_w, px1)):
        c = c.union(_rect((x0, x1, py0, py1), p.carrier_floor - 0.01, zb - p.carrier_floor + 0.01))
    # optical snout + bore centred on the sensor
    c = c.union(cyl(p.aperture_d / 2 + 1.2, zb - p.snout_gap, 0, 0, 0))
    c = c.cut(cyl(p.aperture_d / 2, zb + 2, 0, 0, -1))
    # cable exit through the +y wall, at connector level and above
    cx0, cx1, cy0, cy1 = g["conn"]
    c = c.cut(_rect((cx0 - p.conn_clear, cx1 + p.conn_clear, py1 - 1, g["outer"][3] + 1), p.carrier_floor, H + 1))
    # orientation mark: notch on the connector end, outside corner
    c = c.cut(cyl(1.2, H + 2, g["outer"][1], g["outer"][3], -1))
    if not test_fit:
        ox0, ox1, oy0, oy1 = g["outer"]
        for (sx, sy) in g["screws"]:
            ear = box(p.ear + 0.02, 10.0, H, sx, sy, 0).edges("|Z").fillet(1.5)
            c = c.union(ear)
            c = c.cut(cyl(p.m3_clear / 2, H + 2, sx, sy, -1))
            c = c.cut(hex_prism(p.m3_nut_af + p.nut_fit, p.m3_nut_t + 0.3, sx, sy, H - p.m3_nut_t - 0.3))
    return c


def hood_local(p: P, z0):
    d = p.d()
    g = sensor_geom(p)
    hw = p.hood_wall
    h = _rect(g["hood_in"], z0 - 0.01, d["hood_h"], hw).edges("|Z").fillet(2.0)
    return h.cut(_rect(g["hood_in"], z0, d["hood_h"] + 1))


def sensor_cap_local(p: P):
    g = sensor_geom(p)
    hw = p.hood_wall
    cap = _rect(g["hood_in"], 0, p.cap_t, hw).edges("|Z").fillet(2.0)
    lip = _rect(g["hood_in"], -p.cap_lip, p.cap_lip, -0.2).cut(_rect(g["hood_in"], -p.cap_lip - 1, p.cap_lip + 2, -1.4))
    cap = cap.union(lip)
    for x, y in g["screws"]:
        cap = cap.cut(cyl(p.m3_clear / 2, 10, x, y, -5))
    sx, sy = g["cable_slot"]
    cap = cap.cut(box(12, 6, 10, sx, sy, -5).edges("|Z").fillet(2.0))
    return cap


def _meas_frame(p):
    mx, my = polar(p.r_pocket, p.ang_meas)
    return mx, my, p.ang_meas + p.hood_rot


def sensor_carrier(p: P, lift=0.0):
    d = p.d()
    mx, my, a = _meas_frame(p)
    return in_frame(sensor_carrier_local(p), mx, my, a, d["z_cover_top"] + lift)


def sensor_cap(p: P):
    d = p.d()
    mx, my, a = _meas_frame(p)
    return in_frame(sensor_cap_local(p), mx, my, a, d["z_cover_top"] + d["hood_h"])


# ------------------------------------------------------------- test hopper
def _rr_sketch(w, h, r):
    return cq.Sketch().rect(w, h).vertices().fillet(r)


def test_hopper(p: P):
    d = p.d()
    z0 = d["z_cover_top"]
    lx, ly = polar(p.r_pocket, p.ang_load)
    mx, my = polar(p.r_pocket, p.ang_meas)
    u = math.degrees(math.atan2(ly - my, lx - mx))   # local +X points away from the hood
    fl_t = 3.0
    ro = p.hopper_out / 2
    w = p.hopper_wall

    # flange (global coords)
    fl = cyl(ro + 4.5, fl_t, lx, ly, z0)
    for sy in (-1, 1):
        hx, hy = _hopper_screw(p, sy)
        fl = fl.union(cyl(5.5, fl_t, hx, hy, z0))
    hx1, hy1 = _hopper_screw(p, 1)
    hx2, hy2 = _hopper_screw(p, -1)
    mxh, myh = (hx1 + hx2) / 2, (hy1 + hy2) / 2
    span = math.hypot(mxh - lx, myh - ly)
    ang = math.degrees(math.atan2(myh - ly, mxh - lx))
    fl = fl.union(box(span, 2 * p.hopper_screw_dy + 11, fl_t, 0, 0, 0)
                  .translate((span / 2, 0, 0)).rotate((0, 0, 0), (0, 0, 1), ang).translate((lx, ly, z0)))

    # funnel (local frame, origin at outlet centre). The wall facing the hood is
    # (nearly) vertical and the hood-side half is narrower, so the hopper never
    # overhangs the sensor hood; the other walls slope >= 49 deg from horizontal.
    H = p.hopper_h
    u0, u1 = -ro + 3.0, p.hopper_reach          # inner top extent along local X
    vn, vp = p.hopper_half_w - 7.0, p.hopper_half_w   # inner top half-widths (-Y side faces the hood corner)
    top_l, top_w = u1 - u0, vn + vp
    tcx, tcy = (u0 + u1) / 2, (vp - vn) / 2
    outer = (cq.Workplane("XY")
             .placeSketch(_rr_sketch(p.hopper_out + 2 * w, p.hopper_out + 2 * w, ro + w - 0.05),
                          _rr_sketch(top_l + 2 * w, top_w + 2 * w, 6.0)
                          .moved(cq.Location(cq.Vector(tcx, tcy, H))))
             .loft(ruled=True))
    inner = (cq.Workplane("XY")
             .placeSketch(_rr_sketch(p.hopper_out, p.hopper_out, ro - 0.05)
                          .moved(cq.Location(cq.Vector(0, 0, -0.01))),
                          _rr_sketch(top_l, top_w, 5.0)
                          .moved(cq.Location(cq.Vector(tcx, tcy, H + 0.01))))
             .loft(ruled=True))
    funnel = outer.cut(inner)
    funnel = in_frame(funnel, lx, ly, u, z0 + fl_t)

    hop = fl.cut(cyl(ro, fl_t + 2, lx, ly, z0 - 1)).union(funnel)
    for sy in (-1, 1):
        hx, hy = _hopper_screw(p, sy)
        hop = hop.cut(cyl(p.m3_clear / 2, fl_t + 2, hx, hy, z0 - 1))
    return hop


# ---------------------------------------------------------------- test stand
def feeder_test_stand(p: P):
    S, t, H = p.plate, 4.0, p.stand_h
    ztop = -p.base_t - 6.0          # bottom of the base bosses
    s = box(S, S, t, z0=ztop - t).edges("|Z").fillet(5)
    s = s.cut(box(84, 84, t + 2, 0, 0, ztop - t - 1).edges("|Z").fillet(6))
    so = p.stand_boss_off
    for x, y in ((so, 0), (-so, 0), (0, so), (0, -so)):
        s = s.cut(cyl(p.m3_clear / 2, t + 2, x, y, ztop - t - 1))
    for sx in (-1, 1):
        wall = box(3.0, S, H, sx * (S / 2 - 1.5), 0, ztop - t - H + 0.01)
        wall = wall.cut(box(5, 70, H - 14, sx * (S / 2 - 1.5), 0, ztop - t - H + 7).edges("|X").fillet(8))
        s = s.union(wall)
    return s


# -------------------------------------------------------------- candy model
def candy(p: P, x, y, z_bottom=0.0):
    """Oblate-spheroid stand-in for one M&M's Mini, lying flat."""
    sph = cq.Workplane("XY").sphere(1.0)
    s = sph.val().scale(1.0)
    m = cq.Matrix([[p.candy_d / 2, 0, 0, 0], [0, p.candy_d / 2, 0, 0], [0, 0, p.candy_t / 2, 0]])
    s = s.transformGeometry(m)
    return cq.Workplane("XY").add(s).translate((x, y, z_bottom + p.candy_t / 2))
