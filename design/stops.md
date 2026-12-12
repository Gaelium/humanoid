# Stops, retention and offboard compute

The provisional handling envelope is level, dry ground, base speed
≤0.18 m/s with a payload, lift descent ≤0.12 m/s, wrist proof load ≤600 g
each. For the 15 mm downward travel screen, use 30 ms as the **maximum
measured fault-to-brake engagement time** at that descent speed. These
are design targets only. Keep the robot disabled pending independent
review and fixture tests. There is no person-safe distance or force
rating from these simulations.

## Command path

Offboard reference generation and vision send a current trajectory fraction
and bounded local setpoints at 200 Hz. [The compiled gate](../native/supervisor.hpp)
tests timing for the common speed fraction. It does not implement a radio,
joint servo or safety-certified controller. It receives a validated
integrity bit, epoch, 32-bit sequence, tick timestamp already mapped to
the local 1 ms clock and a finite signed fraction in [−1,1]. For the
prototype use a fresh, persisted session counter on each boot and reset,
sequence and timestamp monotonic within half the wrap range, checked
identity, packet length, integrity and per-axis caps. Loss of clock
synchrony invalidates the link. No cached plan may issue new timestamps
after loss of laptop validation. Allow one atomic buffer swap per tick.

At 60 ms from the last accepted generation time, drop brake-release
power and ramp the local requests toward zero over 80 ms. Disconnect
the drive at the end of the ramp. A hard trip inhibits both immediately.
A fresh packet on the expiry tick loses to the timeout. Reconnection
does not restart. A local reset edge with safe feedback and zero speed,
then a fresh zero packet and a distinct arm edge, are required. The
first version retained brake release through the ramp and let the lift
descend. It failed all loaded link stops. See [availability](../evidence/link.md)
and the [ordered response](../evidence/stop.md). A stopped gate is an
incomplete job. The tests use host time represented by a counter. The
simulated 1 ms deadline still needs physical worst-case timing tests.

Use a separate hardware timeout with the pulse generators and drive
enables downstream. An MCU that stalls cannot execute its own stop
routine. Gate checking at the next tick tests missed deadlines only.
The bumper, independent end limits, brake power and E-stop circuit must
work without the laptop or network. A latched hardware fault requires
local inspection and reset. Home only under a supervised reduced-speed
procedure. A missing home precludes normal motion.

## Updated mechanical concept

* Keep the two [braked lift motors](https://www.omc-stepperonline.com/nema-23-stepper-motor-2-0nm-283-22oz-in-with-24v-4-5w-electromagnetic-brake-23hs30-5004d-b280).
  The simulated 120 N lift restraint is an effective force. Test delayed
  clamp, independent pawl, cable rupture and belt failure separately.
  The carriage needs an independent catcher on the fixed rail, with a
  short stroke and an energy-absorbing stop. A brake on a broken
  transmission cannot hold the carriage. In the extreme free fall runs
  the carriage hit the chassis, contaminating body-force support estimates.
  Treat post-impact signed margins in those old rows as invalid.
* Spring-apply a replaceable shoe on each 85 mm radius drive wheel.
  Target 2.2 N m per wheel. With an assumed 0.35 friction coefficient
  this takes 74 N normal per shoe. Set 80 N, verify slip torque and
  wear. A lever with 10 mm and 55 mm arms needs about 15 N to stay
  open before losses. Use the dry tread only. Both shoe switches must
  show the same state. A single brake can yaw the chassis by more than
  17 degrees at 0.18 m/s. Loss of either channel is a failed design
  case requiring a fault test. The 9.52 N m simulation is a sensitivity
  point derived from a 2.8 N m shaft brake and reduction. It lost tip
  margin on the high-traction surface. The seller's holding torque gives
  no evidence of dynamic stopping distance.
* At pitch, a spring clamps two friction faces at 32 mm effective radius.
  At μ = 0.30, 115 N per face yields 2.21 N m. A 6 mm / 54 mm lever
  requires about 13 N at the armature. Confirm pad shear transfer to
  the metal spindle. A gravity proof load does not test swinging tools,
  inertia or wet grip loss. The jaw needs a separate retention test.
* Four [BM-P25-20, 24 V variants](https://baomain.com/products/bm-p-25-20)
  are budgeted as **hold-open** magnets, manually seated after a trip.
  The family listing gives 50 N and a 25 × 20 mm housing with M4 mount,
  55 g. That is not a warranted installed force or a dynamic brake rating.
  No pull-in across a gap is assumed. Test hot current, residual attraction,
  armature peeling, dirty faces, undervoltage and release time at the
  actual clamp. Use fast coil suppression sized to the actual coil and
  switch ratings. Block release if there is any disagreement. No power
  is needed to maintain the mechanically clamped state.
* The above hardware adds [an estimated $63.03](../hardware/BOM.md)
  delivered. The model uses bounded dry friction at the affected axes,
  including a sensitivity check on regularization. It does not include
  the extra mass, shoe wear, thermal fade, component delays beyond the
  specified values or moving jaws during a power cut. Qualify the physical
  mechanism independently and rerun with final mass properties.

## Verification basis

For hazard identification start with [ISO 13482](https://www.iso.org/standard/53820.html)
for mobile servant robots and [ISO/TR 23482-1](https://www.iso.org/standard/71564.html)
for test methods. Use [ISO 13850](https://committee.iso.org/standard/59970.html)
for emergency stop design review. The [OSHA robotics technical manual](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4)
provides additional industrial risk-assessment context. These are scope
references. No certification, compliance finding or validated safety
function is claimed. This design still requires an electrical and
mechanical safety review before any supervised physical actuation.

### Correction after the contact audit

The [160 paired repeats](../evidence/stop.md) now use only tire and
caster contact forces transformed into world vertical loads. The old
body-force estimate changed in eight lift crash cases. In the most
distorted row the revised minimum was 63.89 mm. No outcome or other
measurement changed. A support estimate says nothing about the severity
of the falling carriage. Keep all eight as failures.
