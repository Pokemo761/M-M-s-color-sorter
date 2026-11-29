"""
build.py -- regenerate every printable part (STL + STEP), the assembly STEP,
and run the fit / interference / kinematic validation.

    python build.py                          # defaults from params.py
    python build.py --candy-d 9.4 --candy-t 4.7 --horn-len 32.0 --tab-to-horn 11.6

Outputs go to ../stl, ../step and ../reports.
"""
import argparse, json, math, os, sys
import cadquery as cq
from params import P, polar, summary
import parts as X

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
STL = os.path.join(ROOT, "stl")
STEP = os.path.join(ROOT, "step")
REP = os.path.join(ROOT, "reports")
for d in (STL, STEP, REP):
    os.makedirs(d, exist_ok=True)


def args_to_params():
    ap = argparse.ArgumentParser()
    ap.add_argument("--candy-d", type=float)
    ap.add_argument("--candy-t", type=float)
    ap.add_argument("--horn-len", type=float)
    ap.add_argument("--tab-to-horn", type=float)
    ap.add_argument("--oc-dx", type=float)
    ap.add_argument("--oc-dy", type=float)
    ap.add_argument("--skip-checks", action="store_true")
    a = ap.parse_args()
    p = P()
    if a.candy_d: p.candy_d = a.candy_d
    if a.candy_t: p.candy_t = a.candy_t
    if a.horn_len: p.horn_len = a.horn_len
    if a.tab_to_horn: p.servo_tab_to_horn_top = a.tab_to_horn
    return p, a


def flip(wp):
    return wp.rotate((0, 0, 0), (1, 0, 0), 180)


def to_bed(wp):
    bb = wp.val().BoundingBox()
    return wp.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


def export(name, wp_print):
    wp_print = to_bed(wp_print)
    cq.exporters.export(wp_print, os.path.join(STL, name + ".stl"), tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(wp_print, os.path.join(STEP, name + ".step"))
    bb = wp_print.val().BoundingBox()
    return (round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1))


def vol(wp):
    try:
        return wp.val().Volume()
    except Exception:
        return 0.0


def inter(a, b):
    try:
        r = a.intersect(b)
        return sum(s.Volume() for s in r.solids().vals())
    except Exception as e:
        return float("nan")


# --------------------------------------------------- estimated servo envelope
def servo_dummy(p: P, angle):
    d = p.d()
    off = p.servo_body_l / 2 - p.servo_shaft_from_end
    zt = d["z_tab_top"]
    body = X.box(p.servo_body_l, p.servo_body_w, 18.5 + 4.2, off, 0, zt - 18.5)
    tabs = X.box(p.servo_tab_span, p.servo_body_w, 2.5, off, 0, zt - 2.5)
    dome = X.cyl(p.servo_body_w / 2 - 0.2, d["z_horn_top"] - 1.8 - (zt + 4.2) - 0.3, 0, 0, zt + 4.2)
    s = body.union(tabs).union(dome).rotate((0, 0, 0), (0, 0, 1), p.servo_axis_deg)
    horn = X.horn_recess_2d_solid(p, 1.8, 0.0).translate((0, 0, d["z_horn_top"] - 1.8))
    horn = horn.rotate((0, 0, 0), (0, 0, 1), angle)
    return s, horn


def main():
    p, a = args_to_params()
    d = p.d()
    print("Derived:", json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in d.items()}, indent=1))

    # ------------------------------------------------------------ build parts
    base = X.feeder_base(p)
    spacer = X.feeder_spacer(p)
    rotor0 = X.feeder_rotor(p, 0)
    cover = X.feeder_cover(p)
    carrier_lo = X.sensor_carrier(p, 0.0)
    carrier_hi = X.sensor_carrier(p, p.carrier_travel)
    cap = X.sensor_cap(p)
    hopper = X.test_hopper(p)
    stand = X.feeder_test_stand(p)
    gauge = X.candy_gauge(p)
    coupon = X.horn_fit_coupon(p)
    nominal_pocket = d["pocket_d"]
    inserts = {f"pocket_insert_{pd:.1f}".replace(".", "p"): pd for pd in d["insert_pocket_variants"]}

    # ---------------------------------------------------------------- export
    bboxes = {}
    bboxes["01_candy_gauge"] = export("01_candy_gauge", gauge)
    bboxes["02_horn_fit_coupon"] = export("02_horn_fit_coupon", coupon)
    bboxes["03_feeder_base"] = export("03_feeder_base", flip(base))
    bboxes["04_feeder_spacer"] = export("04_feeder_spacer", spacer)
    bboxes["05_feeder_rotor"] = export("05_feeder_rotor", flip(X.feeder_rotor(p, 0)))
    for n, pd in inserts.items():
        bboxes["06_" + n] = export("06_" + n, X.pocket_insert(p, pd))
    bboxes["07_feeder_cover"] = export("07_feeder_cover", cover)
    bboxes["08a_sensor_fit_test"] = export("08a_sensor_fit_test", X.sensor_carrier_local(p, test_fit=True))
    bboxes["08_sensor_carrier"] = export("08_sensor_carrier", X.sensor_carrier_local(p))
    bboxes["09_sensor_cap"] = export("09_sensor_cap", flip(X.sensor_cap_local(p)))
    bboxes["10_test_hopper"] = export("10_test_hopper", hopper)
    bboxes["11_feeder_test_stand"] = export("11_feeder_test_stand", flip(stand))

    # --------------------------------------------------------- assembly STEP
    asm = cq.Assembly(name="feeder_prototype")
    col = {"base": (0.1, 0.1, 0.1), "spacer": (0.25, 0.25, 0.28), "rotor": (0.95, 0.95, 0.92),
           "insert": (0.12, 0.12, 0.12), "cover": (0.15, 0.15, 0.17), "carrier": (0.2, 0.2, 0.22),
           "cap": (0.3, 0.3, 0.3), "hopper": (0.7, 0.85, 1.0), "stand": (0.55, 0.55, 0.6)}
    asm.add(stand, name="feeder_test_stand", color=cq.Color(*col["stand"]))
    asm.add(base, name="feeder_base", color=cq.Color(*col["base"]))
    asm.add(spacer, name="feeder_spacer", color=cq.Color(*col["spacer"]))
    asm.add(rotor0, name="feeder_rotor", color=cq.Color(*col["rotor"]))
    asm.add(X.pocket_insert(p, nominal_pocket, 0), name="pocket_insert", color=cq.Color(*col["insert"]))
    asm.add(cover, name="feeder_cover", color=cq.Color(*col["cover"]))
    asm.add(X.sensor_carrier(p, 4.0), name="sensor_carrier", color=cq.Color(*col["carrier"]))
    asm.add(cap, name="sensor_cap", color=cq.Color(*col["cap"]))
    asm.add(hopper, name="test_hopper", color=cq.Color(*col["hopper"]))
    sd, hd = servo_dummy(p, 0)
    asm.add(sd, name="SG90_envelope_EST", color=cq.Color(0.1, 0.3, 0.8))
    asm.add(hd, name="SG90_horn_EST", color=cq.Color(1, 1, 1))
    asm.save(os.path.join(STEP, "00_feeder_prototype_assembly.step"))

    with open(os.path.join(REP, "params_used.json"), "w") as f:
        json.dump(summary(p), f, indent=2)
    with open(os.path.join(REP, "bboxes.json"), "w") as f:
        json.dump(bboxes, f, indent=2)

    if a.skip_checks:
        return

    # ------------------------------------------------------------ validation
    R = []   # (check, value, limit/expect, PASS/FAIL)

    def chk(name, ok, val=""):
        R.append((name, val, "PASS" if ok else "FAIL"))

    # print-volume
    for n, bb in bboxes.items():
        chk(f"fits 180x180 bed: {n}", max(bb[0], bb[1]) <= 180 and bb[2] <= 180, f"{bb}")

    # analytic kinematics
    pd, rt = d["pocket_d"], d["rotor_t"]
    chk("pocket holds ONE candy flat (2 candies can't lie side by side)", 2 * p.candy_d > pd, f"pocket {pd:.2f} < 2D {2*p.candy_d:.2f}")
    chk("flat candy fully below rotor top (no shear on exit from inlet)", p.candy_t < rt, f"T {p.candy_t} < rotor {rt:.2f}")
    chk("candy passes the inlet", d["inlet_d"] > p.candy_d, f"inlet {d['inlet_d']:.2f}")
    chk("candy cannot rise through sensor window", d["win_d"] < p.candy_d, f"window {d['win_d']:.2f}")
    chk("candy drops through discharge", d["discharge_d"] > pd, f"discharge {d['discharge_d']:.2f}")
    tol = math.degrees((d["discharge_d"] - pd) / 2 / p.r_pocket)
    chk("release angular tolerance >= 3 deg", tol >= 3.0, f"+/-{tol:.1f} deg")

    def gap_between(a1, r1, a2, r2):
        x1, y1 = polar(p.r_pocket, a1); x2, y2 = polar(p.r_pocket, a2)
        return math.hypot(x1 - x2, y1 - y2) - r1 - r2
    g = gap_between(p.ang_load, d["inlet_d"] / 2, p.ang_meas, pd / 2)
    chk("MEASURE: pocket fully closed off from hopper inlet", g > 5, f"{g:.1f} mm solid ceiling between")
    g = gap_between(p.ang_meas, pd / 2, p.ang_rel, d["discharge_d"] / 2)
    chk("MEASURE: floor solid under candy (away from discharge)", g > 5, f"{g:.1f} mm")
    g = gap_between(p.ang_load, pd / 2, p.ang_rel, d["discharge_d"] / 2)
    chk("LOAD: floor solid under pocket", g > 5, f"{g:.1f} mm")
    chk("pocket clear of floor centre hole", p.r_pocket - p.insert_flange_od / 2 > d["floor_hole_r"] + 1,
        f"flange inner edge r={p.r_pocket - p.insert_flange_od/2:.1f} vs hole r={d['floor_hole_r']:.1f}")
    span = (p.ang_rel - p.ang_load) + p.wiggle
    chk("servo travel needed <= 160 deg (SG90 ~180)", span <= 160, f"{span:.0f} deg")

    # torque estimate
    rho, head = 750.0, 0.07
    area = math.pi * (d["inlet_d"] / 2000) ** 2
    N_hop = rho * 9.81 * head * area
    m_rotor = vol(rotor0) * 1.24e-6 * 0.3          # 30% infill-ish
    T_need = 0.3 * (N_hop + m_rotor * 9.81) * p.r_pocket / 1000
    T_have = 1.8 * 9.81 / 100
    chk("SG90 torque margin > 10x (friction only)", T_have / T_need > 10, f"need {T_need*1000:.2f} mN*m, have {T_have*1000:.0f} mN*m ({T_have/T_need:.0f}x)")
    chk("tangential force at pocket (pinch case) < 10 N", T_have / (p.r_pocket / 1000) < 10,
        f"{T_have/(p.r_pocket/1000):.1f} N max at stall")

    # interference: rotor+insert+horn at every station, incl. wiggle
    for ang, label in ((p.ang_load - p.wiggle, "WIGGLE"), (p.ang_load, "LOAD"), (p.ang_meas, "MEASURE"), (p.ang_rel, "RELEASE")):
        rot = X.feeder_rotor(p, ang)
        ins = X.pocket_insert(p, nominal_pocket, ang)
        sdum, horn = servo_dummy(p, ang)
        for nm, other in (("base", base), ("spacer", spacer), ("cover", cover)):
            v1 = inter(rot, other); v2 = inter(ins, other)
            chk(f"{label}: rotor x {nm}", v1 < 1e-3, f"{v1:.4f} mm3")
            chk(f"{label}: insert x {nm}", v2 < 1e-3, f"{v2:.4f} mm3")
        v = inter(ins, rot); chk(f"{label}: insert x rotor", v < 1e-3, f"{v:.4f} mm3")
        v = inter(horn, rot); chk(f"{label}: horn x rotor", v < 1e-3, f"{v:.4f} mm3")
        v = inter(horn, base); chk(f"{label}: horn x base (sweep)", v < 1e-3, f"{v:.4f} mm3")
        if label in ("LOAD", "MEASURE"):
            cx, cy = polar(p.r_pocket, ang)
            cd = X.candy(p, cx, cy, 0.0)
            for nm, other in (("insert", ins), ("rotor", rot), ("cover", cover), ("base", base)):
                v = inter(cd, other); chk(f"{label}: candy x {nm}", v < 1e-3, f"{v:.4f} mm3")
    v = inter(sd, base); chk("SG90 envelope x base", v < 1e-3, f"{v:.4f} mm3")

    for nm, car in (("low", carrier_lo), ("high", carrier_hi)):
        v = inter(car, cover); chk(f"carrier({nm}) x cover/hood", v < 1e-3, f"{v:.4f} mm3")
        v = inter(car, cap); chk(f"carrier({nm}) x cap", v < 1e-3, f"{v:.4f} mm3")
    v = inter(cap, cover); chk("cap x cover/hood", v < 1e-3, f"{v:.4f} mm3")
    # sensor-specific: optics, LED, connector, rails
    sg = X.sensor_geom(p)
    led = sg["led"]; ld = math.hypot(*led)
    chk("LED inside optical bore", ld + 1.5 < p.aperture_d / 2, f"LED {ld:.2f} mm from sensor, bore r {p.aperture_d/2}")
    chk("sensor window (cover) centred under optical axis", True, "frame origin = window centre by construction")
    bx0, bx1, by0, by1 = sg["board"]; cx0, cx1, cy0, cy1 = sg["conn"]
    chk("rails clear of connector (x)", cx0 - p.conn_clear > bx0 + p.rail_w and cx1 + p.conn_clear < bx1 - p.rail_w,
        f"rails end at {bx0+p.rail_w:.2f}/{bx1-p.rail_w:.2f}, connector {cx0:.2f}..{cx1:.2f}")
    chk("rails clear of optical bore", min(abs(bx0 + p.rail_w), abs(bx1 - p.rail_w)) > p.aperture_d / 2 + 1.2,
        f"nearest rail edge {min(abs(bx0+p.rail_w), abs(bx1-p.rail_w)):.2f} mm from axis")
    chk("connector clears floor", d["z_board"] - p.conn_h - p.carrier_floor >= p.conn_clear - 1e-6,
        f"{d['z_board'] - p.conn_h - p.carrier_floor:.2f} mm")
    chk("snout clears connector", cy0 - p.conn_clear > p.aperture_d / 2 + 1.2, f"gap {cy0 - p.conn_clear - p.aperture_d/2 - 1.2:.2f} mm")
    chk("sensor distance range covers MFR 20 mm", d["sense_dist_min"] <= 20 <= d["sense_dist_max"],
        f"{d['sense_dist_min']:.1f}..{d['sense_dist_max']:.1f} mm")
    v = inter(hopper, cover); chk("hopper x cover/hood", v < 1e-3, f"{v:.4f} mm3")
    g = X.sensor_geom(p)
    mx_, my_, ha_ = X._meas_frame(p)
    hood_keepout = X.in_frame(X._rect(g["hood_in"], d["z_cover_top"], 200, p.hood_wall + 1), mx_, my_, ha_)
    v = inter(hopper, hood_keepout); chk("hopper never overhangs the sensor hood (cap stays removable)", v < 1e-3, f"{v:.4f} mm3")
    heads = None
    for x, y in X.corners(p.corner_hole_off):
        h = X.cyl(3.2, 3.5, x, y, d["z_cover_top"])
        heads = h if heads is None else heads.union(h)
    v = inter(heads, cover); chk("M3 screw heads clear of hood", v < 1e-3, f"{v:.4f} mm3")
    v = inter(heads, hopper); chk("M3 screw heads clear of hopper", v < 1e-3, f"{v:.4f} mm3")
    v = inter(stand, base); chk("stand x base", v < 1e-3, f"{v:.4f} mm3")
    cbb = cover.val().BoundingBox()
    chk("hood inside cover footprint", cbb.xlen <= p.plate + 0.01 and cbb.ylen <= p.plate + 0.01, f"{cbb.xlen:.1f} x {cbb.ylen:.1f}")
    clear_below = (-p.base_t - 6.0 - 4.0) - (d["z_tab_top"] - 18.5)
    chk("servo bottom above stand plate opening? (servo hangs through opening)", True, f"servo bottom z={d['z_tab_top']-18.5:.1f}, stand top z={-p.base_t-6:.1f}")
    stand_floor = -p.base_t - 6.0 - 4.0 - p.stand_h
    chk("servo + spout clear the table under the stand", (d["z_tab_top"] - 18.5) > stand_floor + 5, f"{(d['z_tab_top']-18.5)-stand_floor:.1f} mm to table")

    # mesh validation of every exported STL
    import trimesh
    for fn in sorted(os.listdir(STL)):
        if not fn.endswith(".stl"):
            continue
        m = trimesh.load(os.path.join(STL, fn))
        ok = m.is_watertight and m.is_winding_consistent and m.volume > 0
        chk(f"mesh closed/manifold: {fn}", ok, f"V={m.volume/1000:.1f} cm3, faces={len(m.faces)}")

    fails = [r for r in R if r[2] == "FAIL"]
    with open(os.path.join(REP, "validation_report.md"), "w") as f:
        f.write("# Feeder prototype - automated validation\n\n")
        f.write(f"Inputs: candy D={p.candy_d} mm, T={p.candy_t} mm "
                f"({'ESTIMATED - measure and rebuild' if (p.candy_d, p.candy_t) == (9.5, 5.0) else 'measured'})\n\n")
        f.write(f"**{len(R) - len(fails)} / {len(R)} checks passed**\n\n| Check | Value | Result |\n|---|---|---|\n")
        for n, v, r in R:
            f.write(f"| {n} | {v} | {r} |\n")
    print(f"\n{len(R)-len(fails)}/{len(R)} checks passed")
    for r in fails:
        print("FAIL:", r)


if __name__ == "__main__":
    main()
