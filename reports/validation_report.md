# Feeder prototype - automated validation

Inputs: candy D=10.0 mm, T=5.5 mm (measured)

**112 / 112 checks passed**

| Check | Value | Result |
|---|---|---|
| fits 180x180 bed: 01_candy_gauge | (118.0, 44.0, 2.0) | PASS |
| fits 180x180 bed: 02_horn_fit_coupon | (86.0, 46.0, 4.2) | PASS |
| fits 180x180 bed: 03_feeder_base | (120.0, 120.0, 22.0) | PASS |
| fits 180x180 bed: 04_feeder_spacer | (120.0, 120.0, 6.4) | PASS |
| fits 180x180 bed: 05_feeder_rotor | (83.0, 83.0, 6.1) | PASS |
| fits 180x180 bed: 06_pocket_insert_11p0 | (18.0, 18.0, 6.0) | PASS |
| fits 180x180 bed: 06_pocket_insert_11p5 | (18.0, 18.0, 6.0) | PASS |
| fits 180x180 bed: 06_pocket_insert_12p0 | (18.0, 18.0, 6.0) | PASS |
| fits 180x180 bed: 06_pocket_insert_12p5 | (18.0, 18.0, 6.0) | PASS |
| fits 180x180 bed: 07_feeder_cover | (120.0, 120.0, 28.1) | PASS |
| fits 180x180 bed: 08a_sensor_fit_test | (27.0, 36.9, 9.4) | PASS |
| fits 180x180 bed: 08_sensor_carrier | (43.0, 36.9, 12.1) | PASS |
| fits 180x180 bed: 09_sensor_cap | (47.5, 55.1, 4.0) | PASS |
| fits 180x180 bed: 10_test_hopper | (69.2, 70.2, 58.9) | PASS |
| fits 180x180 bed: 11_feeder_test_stand | (120.0, 120.0, 54.0) | PASS |
| pocket holds ONE candy flat (2 candies can't lie side by side) | pocket 11.50 < 2D 20.00 | PASS |
| flat candy fully below rotor top (no shear on exit from inlet) | T 5.5 < rotor 6.10 | PASS |
| candy passes the inlet | inlet 12.50 | PASS |
| candy cannot rise through sensor window | window 9.00 | PASS |
| candy drops through discharge | discharge 15.50 | PASS |
| release angular tolerance >= 3 deg | +/-3.8 deg | PASS |
| MEASURE: pocket fully closed off from hopper inlet | 24.5 mm solid ceiling between | PASS |
| MEASURE: floor solid under candy (away from discharge) | 16.5 mm | PASS |
| LOAD: floor solid under pocket | 41.9 mm | PASS |
| pocket clear of floor centre hole | flange inner edge r=21.0 vs hole r=18.6 | PASS |
| servo travel needed <= 160 deg (SG90 ~180) | 147 deg | PASS |
| SG90 torque margin > 10x (friction only) | need 1.58 mN*m, have 177 mN*m (112x) | PASS |
| tangential force at pocket (pinch case) < 10 N | 5.9 N max at stall | PASS |
| WIGGLE: rotor x base | 0.0000 mm3 | PASS |
| WIGGLE: insert x base | 0.0000 mm3 | PASS |
| WIGGLE: rotor x spacer | 0.0000 mm3 | PASS |
| WIGGLE: insert x spacer | 0.0000 mm3 | PASS |
| WIGGLE: rotor x cover | 0.0000 mm3 | PASS |
| WIGGLE: insert x cover | 0.0000 mm3 | PASS |
| WIGGLE: insert x rotor | 0.0000 mm3 | PASS |
| WIGGLE: horn x rotor | 0.0000 mm3 | PASS |
| WIGGLE: horn x base (sweep) | 0.0000 mm3 | PASS |
| LOAD: rotor x base | 0.0000 mm3 | PASS |
| LOAD: insert x base | 0.0000 mm3 | PASS |
| LOAD: rotor x spacer | 0.0000 mm3 | PASS |
| LOAD: insert x spacer | 0.0000 mm3 | PASS |
| LOAD: rotor x cover | 0.0000 mm3 | PASS |
| LOAD: insert x cover | 0.0000 mm3 | PASS |
| LOAD: insert x rotor | 0.0000 mm3 | PASS |
| LOAD: horn x rotor | 0.0000 mm3 | PASS |
| LOAD: horn x base (sweep) | 0.0000 mm3 | PASS |
| LOAD: candy x insert | 0.0000 mm3 | PASS |
| LOAD: candy x rotor | 0.0000 mm3 | PASS |
| LOAD: candy x cover | 0.0000 mm3 | PASS |
| LOAD: candy x base | 0.0000 mm3 | PASS |
| MEASURE: rotor x base | 0.0000 mm3 | PASS |
| MEASURE: insert x base | 0.0000 mm3 | PASS |
| MEASURE: rotor x spacer | 0.0000 mm3 | PASS |
| MEASURE: insert x spacer | 0.0000 mm3 | PASS |
| MEASURE: rotor x cover | 0.0000 mm3 | PASS |
| MEASURE: insert x cover | 0.0000 mm3 | PASS |
| MEASURE: insert x rotor | 0.0000 mm3 | PASS |
| MEASURE: horn x rotor | 0.0000 mm3 | PASS |
| MEASURE: horn x base (sweep) | 0.0000 mm3 | PASS |
| MEASURE: candy x insert | 0.0000 mm3 | PASS |
| MEASURE: candy x rotor | 0.0000 mm3 | PASS |
| MEASURE: candy x cover | 0.0000 mm3 | PASS |
| MEASURE: candy x base | 0.0000 mm3 | PASS |
| RELEASE: rotor x base | 0.0000 mm3 | PASS |
| RELEASE: insert x base | 0.0000 mm3 | PASS |
| RELEASE: rotor x spacer | 0.0000 mm3 | PASS |
| RELEASE: insert x spacer | 0.0000 mm3 | PASS |
| RELEASE: rotor x cover | 0.0000 mm3 | PASS |
| RELEASE: insert x cover | 0.0000 mm3 | PASS |
| RELEASE: insert x rotor | 0.0000 mm3 | PASS |
| RELEASE: horn x rotor | 0.0000 mm3 | PASS |
| RELEASE: horn x base (sweep) | 0.0000 mm3 | PASS |
| SG90 envelope x base | 0.0000 mm3 | PASS |
| carrier(low) x cover/hood | 0.0000 mm3 | PASS |
| carrier(low) x cap | 0.0000 mm3 | PASS |
| carrier(high) x cover/hood | 0.0000 mm3 | PASS |
| carrier(high) x cap | 0.0000 mm3 | PASS |
| cap x cover/hood | 0.0000 mm3 | PASS |
| LED inside optical bore | LED 3.66 mm from sensor, bore r 6.0 | PASS |
| sensor window (cover) centred under optical axis | frame origin = window centre by construction | PASS |
| rails clear of connector (x) | rails end at -7.59/13.01, connector -5.36..10.28 | PASS |
| rails clear of optical bore | nearest rail edge 7.59 mm from axis | PASS |
| connector clears floor | 0.80 mm | PASS |
| snout clears connector | gap 10.58 mm | PASS |
| sensor distance range covers MFR 20 mm | 13.3..23.3 mm | PASS |
| hopper x cover/hood | 0.0000 mm3 | PASS |
| hopper never overhangs the sensor hood (cap stays removable) | 0.0000 mm3 | PASS |
| M3 screw heads clear of hood | 0.0000 mm3 | PASS |
| M3 screw heads clear of hopper | 0.0000 mm3 | PASS |
| stand x base | 0.0000 mm3 | PASS |
| hood inside cover footprint | 120.0 x 120.0 | PASS |
| servo bottom above stand plate opening? (servo hangs through opening) | servo bottom z=-30.1, stand top z=-10.0 | PASS |
| servo + spout clear the table under the stand | 33.9 mm to table | PASS |
| mesh closed/manifold: 01_candy_gauge.stl | V=8.3 cm3, faces=21928 | PASS |
| mesh closed/manifold: 02_horn_fit_coupon.stl | V=15.3 cm3, faces=4108 | PASS |
| mesh closed/manifold: 02b_horn_fit_coupon_v2.stl | V=22.9 cm3, faces=6632 | PASS |
| mesh closed/manifold: 03_feeder_base.stl | V=58.8 cm3, faces=10404 | PASS |
| mesh closed/manifold: 04_feeder_spacer.stl | V=56.3 cm3, faces=4080 | PASS |
| mesh closed/manifold: 05_feeder_rotor.stl | V=30.8 cm3, faces=3560 | PASS |
| mesh closed/manifold: 05_feeder_rotor_1dot.stl | V=30.8 cm3, faces=3560 | PASS |
| mesh closed/manifold: 05_feeder_rotor_2dot.stl | V=30.8 cm3, faces=3560 | PASS |
| mesh closed/manifold: 05_feeder_rotor_3dot.stl | V=30.9 cm3, faces=3560 | PASS |
| mesh closed/manifold: 06_pocket_insert_11p0.stl | V=0.6 cm3, faces=2520 | PASS |
| mesh closed/manifold: 06_pocket_insert_11p5.stl | V=0.5 cm3, faces=2520 | PASS |
| mesh closed/manifold: 06_pocket_insert_12p0.stl | V=0.5 cm3, faces=2520 | PASS |
| mesh closed/manifold: 06_pocket_insert_12p5.stl | V=0.4 cm3, faces=2520 | PASS |
| mesh closed/manifold: 07_feeder_cover.stl | V=65.7 cm3, faces=6770 | PASS |
| mesh closed/manifold: 08_sensor_carrier.stl | V=5.8 cm3, faces=3138 | PASS |
| mesh closed/manifold: 08a_sensor_fit_test.stl | V=3.7 cm3, faces=1050 | PASS |
| mesh closed/manifold: 09_sensor_cap.stl | V=6.6 cm3, faces=2104 | PASS |
| mesh closed/manifold: 10_test_hopper.stl | V=14.2 cm3, faces=3664 | PASS |
| mesh closed/manifold: 11_feeder_test_stand.stl | V=50.5 cm3, faces=4200 | PASS |
