"""The AM-ARM200 behind the shared robot interface, and a mock of it that touches things.

    kin, robot, link    kinematics, rig.api.Robot over the bridge, and its requests with short timeouts
    simbus, mockbridge  the mock: MuJoCo servos, table and objects behind the bridge's own code
    setup, stopkey      what only the owner knows, the guard in front of the real arm, the stop key
    player, trial, run  plans for block, spoon and plate rim; one try; the trial runner with its prediction gate
    faults              every injected fault must stop the loop
    replay, fit, calibrate, predict     logs back into the simulator, error ranges, the frozen success rate
    sweep               which unknown of the arm matters most, and which object fits the stock hinge jaw
    collect             finished batches to arm/results/ and a short text
    checklist           the owner's page for the first day back, generated
    bridge, bf, models  copies with their licences; arm/sources.json has commits, hashes and edits

Nothing in here has moved a real arm. Agents may only use the mock. The copy of robot-sim's bridge was changed: every bus driver
but the mock asks ``setup.guard_bus`` before it opens a port or turns torque on, and says what the servos did not confirm.
"""
