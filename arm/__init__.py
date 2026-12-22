"""The AM-ARM200 behind the shared robot interface, and a mock of it that touches things.

    kin, robot, link    kinematics, rig.api.Robot over the bridge, and its requests with short timeouts
    simbus, mockbridge  the mock: MuJoCo servos, table and objects behind robot-sim's unmodified bridge
    setup, stopkey      what only the owner knows, the guard in front of the real arm, the stop key
    player, trial, run  plans for block, spoon and plate rim; one try; the trial runner with its prediction gate
    faults              every injected fault must stop the loop
    replay, fit, calibrate, predict     logs back into the simulator, error ranges, the frozen success rate
    checklist           the owner's page, generated
    bridge, bf, models  copies with their licences; arm/sources.json has commits, hashes and edits

Nothing in here has moved a real arm. Agents may only use the mock.
"""
