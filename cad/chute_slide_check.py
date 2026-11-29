import math, time, cadquery as cq, trimesh
import sorter3 as s3, chute_slide as cs
from parts import feeder_test_stand, feeder_base
from params import P
t=time.time()
c=cs.chute_local()
print("valid", c.val().isValid(), "vol", round(c.val().Volume(),1), round(time.time()-t,1),"s")
pr=cs.chute_print()
cq.exporters.export(pr, "../stl/30b_chute_slide.stl", tolerance=0.05, angularTolerance=0.1)
cq.exporters.export(cs.chute(0), "../step/30b_chute_slide.step")
m=trimesh.load("../stl/30b_chute_slide.stl"); print("watertight", m.is_watertight, "size", m.extents.round(1))
p=P()
tray=s3.cup_tray(); servo=s3.servo2_dummy()
stand=feeder_test_stand(p); base=feeder_base(p)
others={"tray":tray,"servo2":servo,"stand":stand,"feeder_base":base}
angs=[s3.cup_angle(i) for i in range(6)]+[s3.cup_angle(0)-12, s3.cup_angle(5)+12]
for a in angs:
    ch=cs.chute(a)
    res={k:round(ch.intersect(v).val().Volume(),3) if ch.intersect(v).vals() else 0 for k,v in others.items()}
    print(f"angle {a:6.1f}", res)
