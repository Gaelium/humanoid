"""Package 5: the hand. One parameter file, CAD as code, a MuJoCo model from the same numbers and a grip bench.

  params.py    every dimension. BROAD and SLIM differ only in the fields of ``Hand``.
  order.py     what to print first, how to read the coupons, how to put a hand together. For the owner: start there.
  cad.py       CadQuery solids of both hands, the palm for the two roll drives, and the fit coupons.
  export.py    STEP, STL, print plates and manifest.json (measured from the solids).
  mjcf.py      the MuJoCo hand from params.py and the manifest, its jaw drive and its locking toe: bench hand, or an edit of the G7 robot.
  onrobot.py   puts the hands on every simulated robot made inside installed(): drive, closing, toe friction.
  grip.py      simq entry: hold a mug, a plate, a spoon and a folded strip, with two hands or one.
  wrist.py     simq entry: what a scored run asks of the screw joint between axle and palm. Also its strength, and a fall. By calculation.
  sprung.py    the hand of the present robot with the printed toe, for package 3.
  grip_runs.csv  200 runs of batch pkg5-grip01, simulated with the FIRST model: soft drive, whole toe free, no closing law. History
               only. Its successor is batch pkg5-grip06: python -m hardware.hand.grip csv pkg5-grip06 > hardware/hand/grip_runs.csv
  reach.py     simq entry: can the hand get into the rooms? Plans only. Also writes jobs/, the same rooms with physics
  parts.csv    what to buy, with source and date. Nothing has been bought.  price.py  the sum for a pair.
  tests/       CAD, model and manifest must agree.

Nothing here has been printed, bought, assembled or run on hardware. The mechanism is a re-modelled and
stretched Robonine parallel gripper (CERN-OHL-P-2.0); see NOTICE.
"""
