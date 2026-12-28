"""Package 5: the hand. One parameter file, CAD as code, a MuJoCo model from the same numbers and a grip bench.

  params.py    every dimension. BROAD and SLIM differ only in the fields of ``Hand``.
  order.py     what to print first, how to read the coupons, how to put a hand together. For the owner: start there.
  cad.py       CadQuery solids of both hands, the palm for the two roll drives, and the fit coupons.
  export.py    STEP, STL, print plates and manifest.json (measured from the solids).
  mjcf.py      the MuJoCo hand from params.py and the manifest, its jaw drive and its locking toe: bench hand, or an edit of the G7 robot.
  onrobot.py   puts the hands on every simulated robot made inside installed(): drive, closing, toe friction.
  grip.py      simq entry: hold a mug, a plate, a spoon and a folded strip, with two hands or one.
  wrist.py     simq entry: what a scored run asks of the joint between axle and palm, and the largest loads so far.
  joint.py     what that joint holds: ideas compared, strength, a fall, its coupon. By calculation.
  wristcad.py  A CONCEPT, not released: the wrist from the palm to the forearm, with the force sensor, both drives and the yaw joint. Drawings, plates and pictures: --out.
  wristparams.py  its dimensions, apart from those of the hands, so that a change to it makes no hand look new.
  cell.py      what that sensor feels and what every part of the unit around it holds, with the trials for the bench. By calculation.
  yoke.py      the same for the arms, the teeth, the yaw joint and the cables, and a list of what nobody knows yet.
  bricks.py    arms, cross plates and spindle of that yoke in brick elements, all forces at once.
  loop.py      the bare wires at the pitch axis: the shape of their loop at every angle, its radius and its push.
  teeth.py     outline of the toothed wheels of the wrist and the stress at the root of a tooth as it is drawn.
  sprung.py    the hand of the present robot with the printed toe, for package 3.
  spring.py    the force of the toe spring by calculation, the height of its blades and the grams on the page.
  grip_runs.csv  500 simulated runs of batch pkg5-grip06, by python -m hardware.hand.grip csv pkg5-grip06. Rows that differ only in "test" (fade, pull) are the
               same grip up to the end of the carry, so count grips and not rows. Its toe weighed .07 g more than the one of today.
  reach.py     simq entry: can the hand get into the rooms? Plans only. Also writes jobs/, the same rooms with physics
  parts.csv    what to buy, with source and date. Nothing has been bought.  price.py  the sum for a pair.
  tests/       CAD, model and manifest must agree.

Nothing here has been printed, bought, assembled or run on hardware. The mechanism is a re-modelled and
stretched Robonine parallel gripper (CERN-OHL-P-2.0); see NOTICE.
"""
