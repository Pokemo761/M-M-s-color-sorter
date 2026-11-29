"""render.py -- assembly / exploded renders, motion-sequence figure, section view
and a dimensioned feeder drawing (PNG + PDF) straight from params.py."""
import os, math, tempfile
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Polygon, FancyArrowPatch
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import trimesh
import cadquery as cq
from params import P, polar
import parts as X
from build import servo_dummy

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "drawings")
os.makedirs(OUT, exist_ok=True)
TMP = tempfile.mkdtemp()


def mesh(wp, tol=0.15):
    fn = os.path.join(TMP, "m.stl")
    cq.exporters.export(wp, fn, tolerance=tol, angularTolerance=0.3)
    return trimesh.load(fn)


def draw(ax, m, color, alpha=1.0, light=np.array([0.4, -0.5, 0.8])):
    light = light / np.linalg.norm(light)
    n = m.face_normals
    shade = 0.45 + 0.55 * np.clip(n @ light, 0, 1)
    c = np.array(color)[None, :] * shade[:, None]
    pc = Poly3DCollection(m.vertices[m.faces], facecolors=np.clip(c, 0, 1), edgecolor="none", alpha=alpha)
    ax.add_collection3d(pc)


def scene(p, offsets, fname, title, elev=28, azim=-60, lift=4.0, angle=0.0):
    d = p.d()
    items = [
        ("stand", X.feeder_test_stand(p), (0.62, 0.62, 0.66)),
        ("servo", servo_dummy(p, angle)[0], (0.15, 0.35, 0.85)),
        ("horn", servo_dummy(p, angle)[1], (0.95, 0.95, 0.95)),
        ("base", X.feeder_base(p), (0.18, 0.18, 0.2)),
        ("rotor", X.feeder_rotor(p, angle), (0.93, 0.93, 0.88)),
        ("insert", X.pocket_insert(p, d["pocket_d"], angle), (0.1, 0.1, 0.1)),
        ("candy", X.candy(p, *polar(p.r_pocket, angle), 0.0), (0.85, 0.1, 0.1)),
        ("spacer", X.feeder_spacer(p), (0.35, 0.35, 0.4)),
        ("cover", X.feeder_cover(p), (0.25, 0.25, 0.3)),
        ("carrier", X.sensor_carrier(p, lift), (0.3, 0.3, 0.33)),
        ("cap", X.sensor_cap(p), (0.4, 0.4, 0.45)),
        ("hopper", X.test_hopper(p), (0.55, 0.75, 0.95)),
    ]
    fig = plt.figure(figsize=(10, 10), dpi=130)
    ax = fig.add_subplot(111, projection="3d")
    allv = []
    for name, wp, col in items:
        m = mesh(wp)
        m.apply_translation([0, 0, offsets.get(name, 0.0)])
        draw(ax, m, col, alpha=0.55 if name == "hopper" else 1.0)
        allv.append(m.vertices)
    V = np.vstack(allv)
    c = (V.max(0) + V.min(0)) / 2
    r = (V.max(0) - V.min(0)).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(title, fontsize=13)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, fname), bbox_inches="tight")
    plt.close(fig)


def motion_sequence(p):
    d = p.d()
    pd, R = d["pocket_d"], p.r_pocket
    steps = [
        ("1  LOAD (agitate)", p.ang_load, "candy drops from hopper\nthrough inlet into pocket;\nfloor below is solid"),
        ("2  MEASURE", p.ang_meas, "pocket sealed by cover;\nsensor sees candy through\nwindow; floor supports it"),
        ("3  RELEASE", p.ang_rel, "pocket over discharge hole;\ncandy falls to chute;\ncover blocks hopper"),
        ("4  RETURN", p.ang_load, "empty pocket swings back\nunder inlet; repeat"),
    ]
    fig, axs = plt.subplots(1, 4, figsize=(18, 5.4), dpi=130)
    for ax, (title, ang, txt) in zip(axs, steps):
        ax.set_aspect("equal"); ax.set_xlim(-50, 50); ax.set_ylim(-50, 50); ax.axis("off")
        ax.add_patch(Circle((0, 0), d["rotor_r"], fc="#eeeeea", ec="k", lw=1.2, zorder=1))
        ax.add_patch(Circle((0, 0), d["floor_hole_r"], fc="none", ec="#888", ls=":", lw=1, zorder=2))
        lx, ly = polar(R, p.ang_load); mx, my = polar(R, p.ang_meas); rx, ry = polar(R, p.ang_rel)
        ax.add_patch(Circle((lx, ly), d["inlet_d"] / 2, fc="none", ec="tab:blue", lw=2, zorder=5))
        ax.text(lx + 9, ly - 3, "inlet\n(cover)", color="tab:blue", fontsize=8)
        ax.add_patch(Circle((mx, my), d["win_d"] / 2, fc="none", ec="tab:green", lw=2, zorder=5))
        ax.text(mx - 4, my + 8, "sensor\nwindow", color="tab:green", fontsize=8)
        ax.add_patch(Circle((rx, ry), d["discharge_d"] / 2, fc="none", ec="tab:red", lw=2, ls="--", zorder=5))
        ax.text(rx - 20, ry + 8, "discharge\n(floor)", color="tab:red", fontsize=8)
        px, py = polar(R, ang)
        ax.add_patch(Circle((px, py), p.insert_flange_od / 2, fc="#222", ec="k", zorder=3))
        ax.add_patch(Circle((px, py), pd / 2, fc="#555", ec="k", zorder=4))
        if title.startswith(("1", "2", "3")):
            ax.add_patch(Circle((px, py), p.candy_d / 2, fc="#d33", ec="k", zorder=6, alpha=0.9))
        ax.annotate("", xy=polar(R + 14, ang), xytext=(0, 0),
                    arrowprops=dict(arrowstyle="->", color="k", lw=1.5))
        ax.set_title(f"{title}   ({ang:.0f} deg)", fontsize=11)
        ax.text(0, -49, txt, ha="center", va="bottom", fontsize=9)
    fig.suptitle("Single-pocket rotary escapement - top view (servo angle = rotor angle; CCW positive)", fontsize=13)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "feeder_motion_sequence.png"), bbox_inches="tight")
    plt.close(fig)


def section(p):
    """Vertical section through the axis and the MEASURE station."""
    d = p.d()
    ang = p.ang_meas
    parts_ = [
        ("base", X.feeder_base(p), "#333"), ("spacer", X.feeder_spacer(p), "#666"),
        ("rotor", X.feeder_rotor(p, ang), "#ddd"), ("insert", X.pocket_insert(p, d["pocket_d"], ang), "#111"),
        ("cover", X.feeder_cover(p), "#444"), ("carrier", X.sensor_carrier(p, 4.0), "#555"),
        ("cap", X.sensor_cap(p), "#777"), ("candy", X.candy(p, *polar(p.r_pocket, ang), 0), "#d22"),
        ("servo", servo_dummy(p, ang)[0], "#3355cc"), ("horn", servo_dummy(p, ang)[1], "#bbb"),
    ]
    a = math.radians(ang)
    normal = [-math.sin(a), math.cos(a), 0.0]
    fig, ax = plt.subplots(figsize=(12, 6.5), dpi=130)
    for name, wp, col in parts_:
        m = mesh(wp, 0.05)
        sec = m.section(plane_origin=[0, 0, 0], plane_normal=normal)
        if sec is None:
            continue
        T = np.eye(4)
        planar, to3 = sec.to_2D(normal=normal)
        # build our own projection: horizontal = radial distance along station direction, vertical = z
        for ent in sec.entities:
            pts = sec.vertices[ent.points]
            h = pts[:, 0] * math.cos(a) + pts[:, 1] * math.sin(a)
            ax.fill(h, pts[:, 2], color=col, alpha=0.9, lw=0.4, ec="k")
    mz = d["z_cover_top"]
    ax.annotate("", xy=(p.r_pocket + 13, p.candy_t), xytext=(p.r_pocket + 13, mz + 4.0 + d["z_board"] - 4.0),
                arrowprops=dict(arrowstyle="<->", color="tab:green"))
    ax.text(p.r_pocket + 14, (p.candy_t + mz + 5) / 2, f"sensor-to-candy\n{d['sense_dist_min']:.1f}-{d['sense_dist_max']:.1f} mm\n(adjust with 2x M3 jack screws)",
            color="tab:green", fontsize=8, va="center")
    ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_xlabel("distance from feeder axis along MEASURE direction [mm]"); ax.set_ylabel("z [mm]  (0 = floor top)")
    ax.set_title("Section through feeder axis and MEASURE station (candy supported by floor, sealed by cover, viewed through window)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "feeder_section_measure.png"), bbox_inches="tight"); plt.close(fig)


def dim(ax, p1, p2, text, off=(0, 0), color="k", fs=8):
    ax.annotate("", xy=p1, xytext=p2, arrowprops=dict(arrowstyle="<->", color=color, lw=0.8))
    ax.text((p1[0] + p2[0]) / 2 + off[0], (p1[1] + p2[1]) / 2 + off[1], text, fontsize=fs, ha="center", color=color,
            bbox=dict(fc="white", ec="none", pad=0.5))


def drawing(p):
    d = p.d()
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(17, 8.5), dpi=130, gridspec_kw=dict(width_ratios=[1.15, 1]))
    # ---- top view
    a1.set_aspect("equal"); a1.set_xlim(-66, 66); a1.set_ylim(-66, 66); a1.grid(alpha=0.2)
    S = p.plate / 2
    a1.add_patch(Rectangle((-S, -S), p.plate, p.plate, fc="none", ec="k", lw=1.2))
    a1.add_patch(Circle((0, 0), d["spacer_bore_r"], fc="none", ec="#999", ls="--"))
    a1.add_patch(Circle((0, 0), d["rotor_r"], fc="#f2f2ee", ec="k"))
    a1.add_patch(Circle((0, 0), d["floor_hole_r"], fc="none", ec="#888", ls=":"))
    R = p.r_pocket
    for ang, lab, col, dia in ((p.ang_load, "L  inlet", "tab:blue", d["inlet_d"]),
                               (p.ang_meas, "M  window", "tab:green", d["win_d"]),
                               (p.ang_rel, "R  discharge", "tab:red", d["discharge_d"])):
        x, y = polar(R, ang)
        a1.add_patch(Circle((x, y), dia / 2, fc="none", ec=col, lw=1.8))
        a1.plot([0, x], [0, y], color=col, lw=0.7, ls="-.")
        a1.text(*polar(R + 11, ang), f"{lab}\n{ang:.0f} deg, d{dia:.1f}", color=col, fontsize=8, ha="center")
    px, py = polar(R, p.ang_load)
    a1.add_patch(Circle((px, py), p.insert_flange_od / 2, fc="none", ec="k", ls="--"))
    a1.add_patch(Circle((px, py), d["pocket_d"] / 2, fc="#bbb", ec="k"))
    # hood outline
    g = X.sensor_geom(p); hx0, hx1, hy0, hy1 = g["hood_in"]; w = p.hood_wall
    mx, my, ha = X._meas_frame(p); c_, s_ = math.cos(math.radians(ha)), math.sin(math.radians(ha))
    corners = [(mx + x * c_ - y * s_, my + x * s_ + y * c_) for x, y in
               ((hx0 - w, hy0 - w), (hx1 + w, hy0 - w), (hx1 + w, hy1 + w), (hx0 - w, hy1 + w))]
    a1.add_patch(Polygon(corners, fc="none", ec="tab:green", lw=1, ls="--"))
    for sx in (-1, 1):
        for sy in (-1, 1):
            a1.add_patch(Circle((sx * p.corner_hole_off, sy * p.corner_hole_off), p.m3_clear / 2, fc="none", ec="k"))
    dim(a1, (-S, -62), (S, -62), f"{p.plate:.0f}")
    dim(a1, (0, 0), polar(R, -25), f"R{R:.0f}", off=(3, -3))
    dim(a1, (-d["rotor_r"], -47), (d["rotor_r"], -47), f"rotor d{2*d['rotor_r']:.0f}")
    dim(a1, (-p.corner_hole_off, 57), (p.corner_hole_off, 57), f"{2*p.corner_hole_off:.0f} (4x M3)")
    a1.text(-64, 61, "TOP VIEW (cover removed, rotor at LOAD)", fontsize=10, weight="bold")
    a1.text(-64, -58, f"pocket d{d['pocket_d']:.1f} (insert), flange d{p.insert_flange_od:.0f}\n"
            f"floor centre hole d{2*d['floor_hole_r']:.0f} (horn sweep)", fontsize=8)
    # ---- stack-up table
    a2.axis("off")
    rows = [
        ("Candy D x T", f"{p.candy_d} x {p.candy_t}", "EST -> measure"),
        ("Pocket ID", f"{d['pocket_d']:.2f}", "D + 1.5"),
        ("Rotor thickness = pocket depth", f"{d['rotor_t']:.2f}", "T + 0.6"),
        ("Rotor-to-cover running gap", f"{p.top_gap}", "DES"),
        ("Spacer (ring) thickness", f"{d['spacer_t']:.2f}", "rotor + gap"),
        ("Inlet d / sensor window d", f"{d['inlet_d']:.1f} / {d['win_d']:.1f}", "window < candy"),
        ("Discharge d", f"{d['discharge_d']:.1f}", f"+/-{math.degrees((d['discharge_d']-d['pocket_d'])/2/R):.1f} deg tol."),
        ("Station angles L / M / R", f"{p.ang_load:.0f} / {p.ang_meas:.0f} / {p.ang_rel:.0f}", f"+{p.wiggle:.0f} deg agitation"),
        ("Servo travel used", f"{p.ang_rel - p.ang_load + p.wiggle:.0f} deg", "of ~180"),
        ("z floor top / cover bottom / top", f"0 / {d['z_cover_bot']:.1f} / {d['z_cover_top']:.1f}", ""),
        ("Horn arm top (target)", f"z = {d['z_horn_top']:.1f}", "in rotor recess"),
        ("SG90 ear top face", f"z = {d['z_tab_top']:.1f}", "EST tab->horn 12.0"),
        ("Sensor board pocket", f"{p.sens_w+2*p.sens_fit:.1f} x {p.sens_l+2*p.sens_fit:.1f}", "board 23 x 30.5 face-down"),
        ("Sensor-to-candy distance", f"{d['sense_dist_min']:.1f} - {d['sense_dist_max']:.1f}", "2x M3x20 jack screws"),
        ("Hood height", f"{d['hood_h']:.1f}", f"rotated {p.hood_rot:.0f} deg"),
    ]
    t = a2.table(cellText=[list(r) for r in rows], colLabels=["Dimension", "Value [mm/deg]", "Basis"],
                 loc="upper center", cellLoc="left", colWidths=[0.48, 0.27, 0.25])
    t.auto_set_font_size(False); t.set_fontsize(9); t.scale(1, 1.55)
    a2.set_title("FEEDER STACK-UP (generated from params.py)", fontsize=11, weight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "feeder_dimensioned_drawing.png"), bbox_inches="tight")
    fig.savefig(os.path.join(OUT, "feeder_dimensioned_drawing.pdf"), bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    p = P()
    motion_sequence(p)
    drawing(p)
    section(p)
    scene(p, {}, "feeder_assembly.png", "Feeder calibration prototype - assembled")
    scene(p, {"stand": -70, "servo": -45, "horn": -20, "base": -20, "insert": 10, "rotor": 20, "candy": 32,
              "spacer": 40, "cover": 70, "carrier": 100, "cap": 130, "hopper": 125},
          "feeder_exploded.png", "Feeder calibration prototype - exploded", elev=18)
    print("renders written to", OUT)
