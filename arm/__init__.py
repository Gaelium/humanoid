"""The AM-ARM200 behind the shared robot interface, and a mock of it that touches things.

    kin, robot, link    kinematics, rig.api.Robot over the bridge, and its requests with short timeouts
    simbus, mockbridge  the mock: MuJoCo servos, table and objects behind robot-sim's unmodified bridge
    setup, stopkey      what only the owner knows, the guard in front of the real arm, the stop key
    player, trial, run  plans for block, spoon and plate rim; one try; the trial runner with its prediction gate
    faults              every injected fault must stop the loop
    replay, fit, calibrate, predict     logs back into the simulator, error ranges, the frozen success rate
    sweep               which unknown of the arm matters most, and which object fits the stock hinge jaw
    collect             finished batches to arm/results/ and a short text
    checklist           the owner's page for the first day back, generated
    bridge, bf, models  copies with their licences; arm/sources.json has commits, hashes and edits

Nothing in here has moved a real arm. Agents may only use the mock. Importing this package puts the owner's guard in
front of every bus driver of the bridge except the mock, also for ``python -m arm.bridge``, whose files stay unmodified.
"""
from .bridge import drivers as _drivers

_create = _drivers.create


def _guarded(protocol):
    if protocol != "mock":
        from . import setup
        try:
            setup.guard(setup.owner_config(), setup.owner_present)
        except setup.Refused as e:
            raise PermissionError(str(e)) from None
    return _create(protocol)


_drivers.create = _guarded
