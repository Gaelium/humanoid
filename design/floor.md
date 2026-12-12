# Floor contact experiment F1

The tool starts between open jaws with 0.6 mm clearance. Finite finger
motors close over 105 ms and the head rests on four skids. There is no weld,
tool actuator, attached marker constraint, forced head motion or prescribed
base trajectory in the physics. The tube has a pitch hinge and sprung yaw
swivel on a free 6 DoF head. The coordinated drive follows 78% of the
requested fore-aft motion using velocity-controlled powered contacts. The
fixed-base condition asks those wheels to hold position. Inactive arm mass
is represented at chassis height in the one-hand screen.

## Assumptions

* [Machine](../robot/machine.py) defines a reconstructed Aha and a proposed
  higher-stiffness arm called Twin. These are design points. All torque,
  friction and duty budgets are assumed. Lift moves vertically, shoulder and
  elbow rotate in the horizontal plane, followed by yaw, pitch and roll.
  Lift effort is N, other drives N m. Arrays in the ledger follow this order.
* A pair of spherical rolling contacts approximates the differential wheels.
  The small low-friction rear contact approximates a caster. Peak longitudinal
  velocity discrepancy integrated over time bounds either drive's accumulated
  slip. Gravity margin is the distance from projected COM to the nearest
  support edge. Dynamic margin uses the barycentric center of pressure from
  three measured vertical reactions after a 50 ms first-order filter.
  Tip estimates assume contact stays near nominal hub coordinates and use a
  level base. They become unreliable after contact loss.
* [Floor inputs](../robot/floor.py) represent a synthetic 3.2 kg stick, 7 kg
  upright, 2.05 kg hose wand and 0.7 kg flat mop. A straight cylindrical grip
  section, uniform pole mass and four rounded skids are approximations. A
  smooth opposing drag rises from 72% to 100% near the rug, plus low skid
  friction and the actual raised 4 mm edge. Drag tapers near zero speed.
  The input is a running resistance scale, not the total applied force.
  The steady yaw resistance is an estimate. Hose pull is a constant bias
  with a coarse straight-segment chassis test. No flexible cord dynamics.
* A 1 ms implicitfast physics step and 5 ms measurement sampling separate
  contact response from 66 or 200 Hz sampled targets. Internal drive damping
  acts each step. Play on commanded position approximates residual backlash.
  Torque clipping, slew limits, Coulomb loss, inertias and gravity are active.
  Wrist wrench is the norm at the forearm cut including hand inertia. RMS
  duty divides each drive's stroke RMS effort by an assumed continuous value.
  This screens repeated-stroke duty. It does not predict winding temperature.
* The self-centering option couples only two jaw **slides** per arm with a
  compliant joint equality standing in for racks and a pinion. Both fingers
  still need friction to hold the free shaft. Grip drift is the largest change
  in palm center relative to its initial material point, expressed in pole
  coordinates after settling. Mid-pad drift separates free-slide centering
  error from motion through the pads. Report both.
* Head reference goes 245 mm across a seam 122 mm from start, reverses 90 mm,
  turns 0.33 rad while shifting sideways, then returns to the near side in
  an offset lane. A tilted shaft and the resting head set each desired wrist
  pose. Inverse solutions are checked against independent MuJoCo kinematics.
  This is a short maneuver with the head already placed. No suction, pickup
  or room coverage can be inferred.
