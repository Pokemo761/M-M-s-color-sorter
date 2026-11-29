"""Hopper stirrer add-on (v5): a bridge cap that sits on the EXISTING test hopper,
holds a third SG90 upside-down above the outlet, and swings a curved
"dough-hook" tine down to just above the nozzle to break candy arches.

Local frame (same as test_hopper's funnel frame):
  origin = outlet centre at the bottom of the funnel (top of the hopper flange),
  +X     = away from the sensor hood (the wide side of the hopper),
  z = 0  = funnel bottom, z = H = hopper rim top.
Nothing here changes the cover, the hopper or the feeder.
"""
import math
import cadquery as cq
from params import P, polar
from parts import cyl, box, in_frame, horn_recess_2d_solid, _rr_sketch

# ------------------------------------------------------------- parameters
HUB_GAP = 1.5          # [DES] hub underside above hopper rim
HUB_T = 5.5            # [DES] hub thickness (horn recess 3.2 + 2.3 floor)
HUB_R0, HUB_R1 = 6.0, 3.6      # [DES] hub centre / arm-tip radii
HUB_REACH = 16.5       # [DES] arm-tip circle centre from axis
SPOKE_W, SPOKE_T = 6.0, 3.5    # [DES]
TINE_R_BOT, TINE_K = 4.5, 0.22  # [DES] tine path radius r(h) = R_BOT + K*h  (h = height above funnel bottom)
TINE_TWIST = 25.0      # [DES] deg; tine leans toward +Y lower down (dough-hook curve)
TINE_D_TIP, TINE_D_TOP = 2.6, 3.8   # [DES]
TINE_H_TIP = 3.0       # [DES] tip stays 3 mm above funnel bottom = 6 mm above cover top
SWING = 45.0           # [DES] +/- stirrer swing (firmware STIR_US_SWING ~ 500 us)
SWEEP_CLEAR = 1.5      # [DES]
FRAME_WALL = 2.0       # [DES]
PLATE_T = 4.0          # [DES]
SKIRT_H, SKIRT_CLEAR = 6.0, 0.35   # [DES] sleeve that drops over the hopper rim
BEAM_X = 9.0           # [DES] plate covers x < BEAM_X; filling opening is x > BEAM_X


def _geom(p: P):
    ro = p.hopper_out / 2
    H = p.hopper_h
    u0, u1 = -ro + 3.0, p.hopper_reach
    vn, vp = p.hopper_half_w - 7.0, p.hopper_half_w
    g = dict(H=H, u0=u0, u1=u1, vn=vn, vp=vp, w=p.hopper_wall)
    g["z_hub_bot"] = H + HUB_GAP
    g["z_hub_top"] = g["z_hub_bot"] + HUB_T
    # horn sits in the recess exactly like in the rotor (ceiling 1 mm past the horn face)
    g["z_horn_face"] = g["z_hub_top"] - (p.horn_recess_depth - p.horn_top_below_ceiling)
    g["z_plate_top"] = g["z_horn_face"] + p.servo_tab_to_horn_top   # ear face rests here
    g["z_plate_bot"] = g["z_plate_top"] - PLATE_T
    g["sweep_r"] = HUB_REACH + HUB_R1 + SWEEP_CLEAR + 0.5
    return g


def _rrect(x0, x1, y0, y1, r):
    return _rr_sketch(x1 - x0, y1 - y0, r).moved(cq.Location(cq.Vector((x0 + x1) / 2, (y0 + y1) / 2, 0)))


def _interior(p, g, h, extra=0.0):
    """Frame interior footprint: hopper top opening + hub sweep circle."""
    s = (cq.Workplane("XY")
         .placeSketch(_rrect(g["u0"] - extra, g["u1"] + extra, -g["vn"] - extra, g["vp"] + extra, 5.0 + extra))
         .extrude(h))
    return s.union(cyl(g["sweep_r"] + extra, h))


def stirrer_cap_local(p: P):
    g = _geom(p)
    H, w = g["H"], g["w"]
    zb, zt = H, g["z_plate_top"]
    # walls
    outer = _interior(p, g, zt - zb, FRAME_WALL).translate((0, 0, zb))
    inner = _interior(p, g, zt - zb + 2).translate((0, 0, zb - 1))
    cap = outer.cut(inner)
    # plate (top), with the filling opening on the wide (+X) side
    plate = _interior(p, g, PLATE_T, FRAME_WALL).translate((0, 0, g["z_plate_bot"]))
    plate = plate.cut(box(200, 200, PLATE_T + 2, BEAM_X + 100, 0, g["z_plate_bot"] - 1))
    cap = cap.union(plate)
    # opening frame edge stiffener along x = BEAM_X
    # servo: body along +Y, shaft on the axis
    off = p.servo_body_l / 2 - p.servo_shaft_from_end
    cap = cap.cut(box(p.servo_body_w + 2 * p.servo_clear, p.servo_body_l + 2 * p.servo_clear,
                      PLATE_T + 2, 0, off, g["z_plate_bot"] - 1))
    for sy in (-1, 1):
        hy = off + sy * p.servo_tab_hole_pitch / 2
        pil = (cq.Workplane("XY").workplane(offset=g["z_plate_bot"] - 0.01).center(0, hy)
               .slot2D(1.6 + p.servo_pilot_d, p.servo_pilot_d, angle=90).extrude(PLATE_T + 0.02))
        cap = cap.cut(pil)
    # skirt: sleeve dropping over the outside of the hopper rim (locates the cap)
    def off2d(e, hh, z):
        return (cq.Workplane("XY")
                .placeSketch(_rrect(g["u0"] - w - e, g["u1"] + w + e, -g["vn"] - w - e, g["vp"] + w + e, 6.0 + e))
                .extrude(hh).translate((0, 0, z)))
    skirt = off2d(SKIRT_CLEAR + FRAME_WALL, SKIRT_H + 0.01, H - SKIRT_H).cut(
        off2d(SKIRT_CLEAR, SKIRT_H + 2, H - SKIRT_H - 1))
    # no skirt inside the hub-sweep bulge (it would float when printed plate-down)
    skirt = skirt.cut(cyl(g["sweep_r"] + FRAME_WALL, SKIRT_H + 4, 0, 0, H - SKIRT_H - 2))
    # thick ring above the rim so the skirt's outer face is flush with the wall (no print overhang)
    ring = off2d(SKIRT_CLEAR + FRAME_WALL, zt - H, H).cut(_interior(p, g, zt - H + 2).translate((0, 0, H - 1)))
    cap = cap.union(ring).union(skirt)
    # the frame wall above the rim must not sit INSIDE the hopper opening: remove anything
    # inside the opening below the plate (keeps the candy path clear)
    return cap


def _tine_point(h):
    r = TINE_R_BOT + TINE_K * h
    a = math.radians(TINE_TWIST * (1 - h / 56.5))
    return cq.Vector(r * math.cos(a), r * math.sin(a), h)


def stirrer_local(p: P):
    g = _geom(p)
    zb, zt = g["z_hub_bot"], g["z_hub_top"]
    hub = (cq.Workplane("XY").workplane(offset=zb)
           .placeSketch(cq.Sketch().push([(0, 0)]).circle(HUB_R0)
                        .push([(0, HUB_REACH), (0, -HUB_REACH)]).circle(HUB_R1).reset().hull())
           .extrude(HUB_T))
    r_top = _tine_point(g["z_hub_bot"]).x
    hub = hub.union(box(r_top + 1.0, SPOKE_W, HUB_T, (r_top + 1.0) / 2, 0, zb))   # full-height spoke (prints on the bed)
    # recess opens UPWARD (toward the servo)
    hub = hub.cut(horn_recess_2d_solid(p, p.horn_recess_depth + 0.01, p.horn_fit)
                  .translate((0, 0, zt - p.horn_recess_depth)))
    # slots in the floor for the two small horn screws (any horn hole from r 7 to r 15 lines up)
    for sy in (-1, 1):
        slot = (cq.Workplane("XY").workplane(offset=zb - 1).center(0, sy * 11.0)
                .slot2D(10.0, 2.2, angle=90).extrude(HUB_T))
        hub = hub.cut(slot)
    hub = hub.cut(cyl(2.6, HUB_T + 2, 0, 0, zb - 1))   # screwdriver access to the horn screw
    st = hub
    # tine: loft through tangent-normal circles along the curved path
    hs = [TINE_H_TIP + i * (zb + SPOKE_T * 0.6 - TINE_H_TIP) / 14 for i in range(15)]
    wires = []
    for i, h in enumerate(hs):
        c = _tine_point(h)
        t = (_tine_point(min(h + 0.5, hs[-1] + 0.5)) - _tine_point(max(h - 0.5, hs[0] - 0.5))).normalized()
        dia = TINE_D_TIP + (TINE_D_TOP - TINE_D_TIP) * (h - hs[0]) / (hs[-1] - hs[0])
        wires.append(cq.Wire.makeCircle(dia / 2, c, t))
    tine = cq.Workplane("XY").add(cq.Solid.makeLoft(wires, False))
    tip = cq.Workplane("XY").add(cq.Solid.makeSphere(TINE_D_TIP / 2 - 0.35, _tine_point(hs[0])))
    st = st.union(tine).union(tip)
    return st


def hopper_frame(p: P):
    """(lx, ly, u_deg, z) to place local parts like test_hopper's funnel."""
    d = p.d()
    lx, ly = polar(p.r_pocket, p.ang_load)
    mx, my = polar(p.r_pocket, p.ang_meas)
    u = math.degrees(math.atan2(ly - my, lx - mx))
    return lx, ly, u, d["z_cover_top"] + 3.0   # fl_t = 3.0 in test_hopper


def place(p, local, swing_deg=0.0):
    lx, ly, u, z = hopper_frame(p)
    return in_frame(local.rotate((0, 0, 0), (0, 0, 1), swing_deg), lx, ly, u, z)


def servo3_envelope_local(p: P):
    """Rough SG90 body below the ear face (upside-down), for clearance checks."""
    g = _geom(p)
    off = p.servo_body_l / 2 - p.servo_shaft_from_end
    body_below_ears = p.servo_tab_to_horn_top - 3.2   # case + gear dome, horn excluded (EST)
    return box(p.servo_body_w, p.servo_body_l, body_below_ears, 0, off,
               g["z_plate_top"] - body_below_ears)
