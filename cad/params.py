"""
params.py  --  Single source of truth for the M&M's Minis sorter feeder prototype.

Every dimension is tagged with its provenance:
    [MFR]  manufacturer-published value
    [MEAS] value YOU measured (replace the default, then rebuild)
    [EST]  estimated / preliminary -- must be verified before final print
    [DES]  design choice (clearance, wall, margin) -- tune freely

All units: millimetres, degrees.

Rebuild after editing:   python build.py
Or override from CLI:    python build.py --candy-d 9.4 --candy-t 4.7
"""
from dataclasses import dataclass, field, asdict
import math


@dataclass
class P:
    # ------------------------------------------------------------------ candy
    candy_d: float = 10.0       # [MEAS] gauge: passes 10.0 hole, not 9.5 (Nov 24)  M&M's Minis lentil diameter. MEASURE with candy_gauge.stl (largest of 20 candies)
    candy_t: float = 5.5        # [MEAS] gauge: passes 5.5 slot, not 5.0 (Nov 24)  lentil thickness. MEASURE (largest of 20 candies)

    # ---------------------------------------------------------------- feeder
    pocket_clear: float = 1.5   # [DES]  pocket ID = candy_d + this
    depth_margin: float = 0.6   # [DES]  rotor thickness = candy_t + this (candy sits fully below rotor top)
    top_gap: float = 0.3        # [DES]  rotor top -> cover ceiling running gap
    r_pocket: float = 30.0      # [DES]  pitch radius of pocket from feeder axis
    ang_load: float = 0.0       # [DES]  station angles (CCW, seen from top)
    ang_meas: float = 75.0      # [DES]
    ang_rel: float = 135.0      # [DES]
    wiggle: float = 12.0        # [DES]  agitation swing below the load station (firmware)

    insert_od: float = 15.0     # [DES]  replaceable pocket insert body OD
    insert_flange_od: float = 18.0  # [DES]
    insert_flange_t: float = 1.2    # [DES]
    insert_fit: float = 0.15        # [DES]  radial clearance insert->rotor bore (PLA slip fit)
    rotor_rim: float = 2.5          # [DES]  material outside the insert flange
    rotor_ring_clear: float = 0.5   # [DES]  radial gap rotor OD -> spacer bore

    discharge_extra: float = 4.0    # [DES]  discharge hole = pocket ID + this (gives +/- ~3.8 deg servo tolerance)
    inlet_extra: float = 1.0        # [DES]  cover inlet = pocket ID + this
    win_under_candy: float = 1.0    # [DES]  sensor window = candy_d - this (candy can never pop up through it)

    plate: float = 120.0        # [DES]  square footprint of base / spacer / cover
    base_t: float = 4.0         # [DES]
    cover_t: float = 4.0        # [DES]
    corner_hole_off: float = 52.0   # [DES]  M3 stack screws at (+/-52, +/-52)
    stand_boss_off: float = 54.0    # [DES]  stand/frame screws at edge mid-points

    # ------------------------------------------------------------- SG90 servo
    # TowerPro publishes 22.2-23.1 x 11.8-12.2 mm body; clones vary. Treat as EST until measured.
    servo_body_l: float = 22.8      # [MFR range 22.2-23.1]
    servo_body_w: float = 12.2      # [MFR range 11.8-12.2]
    servo_shaft_from_end: float = 5.9   # [EST]  shaft axis -> nearest body end
    servo_tab_span: float = 32.3    # [EST]  tip-to-tip of mounting ears
    servo_tab_hole_pitch: float = 27.8  # [EST]  ear hole centre spacing
    servo_tab_to_horn_top: float = 13.77 # [MEAS] 32.24 - 18.47 (Nov 24)  ear TOP face -> top face of horn arms (horn fully seated). MEASURE.
    servo_clear: float = 0.3        # [DES]  pocket clearance per side
    servo_pilot_d: float = 1.8      # [DES]  pilot for the self-tapping screws supplied with the SG90
    servo_axis_deg: float = 315.0   # [DES]  direction of the servo's long end (keeps body away from discharge)

    # ---------------------------------------------------- SG90 double-arm horn
    horn_len: float = 34.3      # [MEAS] calipers (Nov 24)  tip-to-tip. MEASURE (or use horn_fit_coupon.stl)
    horn_hub_d: float = 7.0     # [EST]
    horn_tip_w: float = 4.0     # [EST]
    horn_fit: float = 0.05      # [MEAS] coupon fit 0.2 still loose -> tightened  added to every horn width
    horn_recess_depth: float = 3.2  # [DES]  pocket in rotor underside
    horn_top_below_ceiling: float = 1.0  # [DES]  design target: horn arm top this far below recess ceiling

    # ---------------------------------------------- CQRobot TCS34725FN sensor
    # Board coordinates as measured: component side UP, white connector at TOP,
    # origin = bottom-left corner, X along the 23.00 edge, Y along the 30.50 edge.
    sens_w: float = 23.00       # [MFR+MEAS] board X size
    sens_l: float = 30.50       # [MFR+MEAS] board Y size
    sens_pcb_t: float = 1.70    # [MEAS]
    sens_x: float = 14.21       # [MEAS approx] optical sensor centre
    sens_y: float = 3.44        # [MEAS approx]
    led_x: float = 10.60        # [MEAS approx] white LED centre
    led_y: float = 4.02         # [MEAS approx]
    conn_x0: float = 3.93       # [MEAS approx] side-entry 6-pin connector, on COMPONENT side
    conn_x1: float = 19.57      # [MEAS approx]
    conn_y0: float = 22.02      # [MEAS approx] connector edge nearest the sensor
    conn_h: float = 6.37        # [MEAS] height above PCB
    conn_clear: float = 0.8     # [DES]  clearance around connector (overhang past edge NOT verified)
    cable_space: float = 14.0   # [DES]  room past the connector edge for plug + cable bend
    sens_fit: float = 0.4       # [DES]  board -> pocket clearance per side
    rail_w: float = 1.2         # [DES]  board rests face-down on 2 rails under its long edges only
    aperture_d: float = 12.0    # [DES]  optical bore centred on the sensor (LED at 3.7 mm lies inside)
    snout_gap: float = 1.5      # [DES]  snout stops this far below the PCB (unknown parts near sensor)
    carrier_floor: float = 1.2  # [DES]
    carrier_wall: float = 1.6   # [DES]
    ear: float = 8.0            # [DES]  M3 jack-screw ears on both long sides
    carrier_travel: float = 10.0    # [DES]  sensor-to-candy ~13.3..23.3 mm (MFR recommends 20)
    hood_rot: float = 50.0      # [DES]  extra rotation of the sensor frame at MEASURE (hood_search.py: max clearance)
    hood_wall: float = 2.0      # [DES]
    hood_fit: float = 0.25      # [DES]
    cap_t: float = 2.5          # [DES]
    cap_lip: float = 1.5        # [DES]

    # ------------------------------------------------------------- hardware
    m3_clear: float = 3.4       # [DES]
    m3_pilot: float = 2.5       # [DES]  self-tap M3 into PLA
    m3_nut_af: float = 5.5      # [MFR]  ISO 4032 M3 nut across flats
    m3_nut_t: float = 2.4       # [MFR]
    nut_fit: float = 0.3        # [DES]

    # ------------------------------------------------------------ test hopper
    hopper_h: float = 55.0      # [DES]
    hopper_wall: float = 1.8    # [DES]
    hopper_out: float = 14.0    # [DES]  outlet (>= 1.45 x candy_d); verify with real candy
    hopper_reach: float = 48.0  # [DES]  how far the top extends away from the hood
    hopper_half_w: float = 27.0 # [DES]
    hopper_screw_r: float = 46.0    # [DES]
    hopper_screw_dy: float = 9.0    # [DES]

    stand_h: float = 50.0       # [DES]

    # ---------------------------------------------------------------- derived
    def d(self):
        """Derived dimensions (returned as dict so they are easy to print)."""
        x = {}
        x["pocket_d"] = self.candy_d + self.pocket_clear
        x["rotor_t"] = self.candy_t + self.depth_margin
        x["spacer_t"] = x["rotor_t"] + self.top_gap
        x["rotor_r"] = self.r_pocket + self.insert_flange_od / 2 + self.rotor_rim
        x["spacer_bore_r"] = x["rotor_r"] + self.rotor_ring_clear
        x["inlet_d"] = x["pocket_d"] + self.inlet_extra
        x["discharge_d"] = x["pocket_d"] + self.discharge_extra
        x["win_d"] = self.candy_d - self.win_under_candy
        x["floor_hole_r"] = self.horn_len / 2 + 1.5
        # z stack (z = 0 is the floor top surface the rotor slides on)
        x["z_cover_bot"] = x["spacer_t"]
        x["z_cover_top"] = x["spacer_t"] + self.cover_t
        x["z_horn_top"] = self.horn_recess_depth - self.horn_top_below_ceiling
        x["z_tab_top"] = x["z_horn_top"] - self.servo_tab_to_horn_top   # servo ears press on block underside here
        x["servo_block_t"] = -self.base_t - x["z_tab_top"]
        x["z_board"] = self.carrier_floor + self.conn_h + self.conn_clear    # PCB component face, carrier frame
        x["carrier_h"] = x["z_board"] + self.sens_pcb_t + 2.0
        x["hood_h"] = x["carrier_h"] + self.carrier_travel + self.cap_lip + 0.5
        base_dist = self.cover_t + self.top_gap + self.depth_margin + x["z_board"]
        x["sense_dist_min"] = base_dist
        x["sense_dist_max"] = base_dist + self.carrier_travel
        x["insert_pocket_variants"] = [round(self.candy_d + c, 2) for c in (1.0, 1.5, 2.0, 2.5)]
        return x


def polar(r, deg):
    a = math.radians(deg)
    return (r * math.cos(a), r * math.sin(a))


def summary(p: P):
    out = {"inputs": asdict(p), "derived": p.d()}
    return out
