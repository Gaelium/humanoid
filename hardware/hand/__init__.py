"""Package 5: the hand. One parameter file, CAD as code, a MuJoCo model from the same numbers and a grip bench.

  params.py    every dimension. BROAD and SLIM differ only in the fields of ``Hand``.
  order.py     what to print first, how to read the coupons, how to put a hand together. For the owner: start there.
  cad.py       CadQuery solids of both hands, the palm for the two roll drives, and the fit coupons.
  export.py    STEP, STL, print plates and manifest.json (measured from the solids).
  mjcf.py      the MuJoCo hand from params.py and the manifest, its jaw drive and its locking toe: bench hand, or an edit of the G7 robot.
  grip.py      simq entry: hold a mug, a plate, a spoon and a folded strip, with two hands or one.
  grip_runs.csv  the runs of its last batch, simulated
  reach.py     simq entry: does the planner still find a way into the rooms with a hand?
  parts.csv    what to buy, with source and date. Nothing has been bought.  price.py  the sum for a pair.
  tests/       CAD, model and manifest must agree.

Nothing here has been printed, bought, assembled or run on hardware. The mechanism is a re-modelled and
stretched Robonine parallel gripper (CERN-OHL-P-2.0); see NOTICE.
"""
