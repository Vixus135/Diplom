from control_runtime import CommandArbiter, OperatingMode


def test_simulation_accepts_pendant_targets():
    arbiter = CommandArbiter(["J1", "J2", "J3", "J4"])
    assert arbiter.set_targets([1, 2, 3, 4], "pendant") == (1.0, 2.0, 3.0, 4.0)


def test_real_read_only_rejects_motion_targets():
    arbiter = CommandArbiter(["J1", "J2", "J3", "J4"])
    arbiter.set_mode(OperatingMode.REAL_READ_ONLY, "ros2")
    try:
        arbiter.set_targets([0, 0, 0, 0], "pendant")
    except RuntimeError as exc:
        assert "READ_ONLY" in str(exc)
    else:
        raise AssertionError("REAL_READ_ONLY accepted a motion command")


def test_estop_clears_servo_state_and_blocks_motion():
    arbiter = CommandArbiter(["J1"])
    arbiter.set_mode(OperatingMode.REAL_COMMAND, "validated_transport")
    # The public API still requires an explicit servo enable; this test checks
    # the interlock independent of any future physical transport.
    try:
        arbiter.set_servo(True, "validated_transport")
    except RuntimeError:
        pass
    arbiter.set_estop(True)
    assert arbiter.snapshot()["servo_on"] is False
    try:
        arbiter.set_targets([0], "validated_transport")
    except RuntimeError as exc:
        assert "E-stop" in str(exc)
    else:
        raise AssertionError("E-stop did not block motion")
