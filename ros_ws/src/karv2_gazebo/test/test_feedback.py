import math
from karv2_base.wheels import WHEEL_JOINT_NAMES
from karv2_gazebo.feedback import Drive, Encoders, expired


def test_unsigned_counts_and_stale_samples():
    enc = Encoders()
    names = WHEEL_JOINT_NAMES[::-1]
    def read(t, angle):
        return enc.sample(names, [0, 0, 0, angle], t, [20] * 4)
    assert read(1, 0)[0] == [0] * 4
    assert read(2, math.tau / 30)[0] == [0] * 4
    assert read(2, 2) is None and read(3, math.nan) is None
    assert enc.sample(names[:-1], [0] * 3, 3, [20] * 4) is None
    counts, rpm = read(4, 0)
    assert counts == [1, 0, 0, 0] and rpm[0] < 0


def test_feedback_dropout_and_command_expiry():
    assert not expired(299, 0, 300, [(0, 300)])
    assert expired(300, 0, 300, [(299, 300)])
    assert expired(300, 299, 300, [(0, 300)])
    assert expired(1, 0, 300, [(None, 300)])


def test_reversal_deadtime_and_single_wheel_stall():
    drive = Drive()
    def step(now, rpm, n):
        return drive.step(now, [rpm] * 4, [n, n, 0, n], 80, 600)
    assert step(0, 10, 0) == [10] * 4
    assert step(10, -10, 0) == [0] * 4
    assert step(89, -10, 0) == [0] * 4
    assert step(90, -10, 0) == [-10] * 4
    assert step(689, -10, 1) == [-10] * 4
    assert step(690, -10, 2) is None
