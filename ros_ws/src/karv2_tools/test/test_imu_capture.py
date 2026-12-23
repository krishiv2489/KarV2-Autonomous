from types import SimpleNamespace as Msg
import math
import pytest
from karv2_tools.calibration_math import stationary_capture


def capture():
    stamps = range(25000, 1025000, 25000)
    imus = [Msg(boot_id=42, mcu_stamp_us=t, publish_stamp_us=t+800, imu_identity=0x70,
                valid=True, gyro_rad_s=(.01, -.01, .02), accel_m_s2=(0, 0, 9.81)) for t in stamps]
    wheels = [Msg(boot_id=42, mcu_stamp_us=t, STATE_DISARMED=0, state=0, session_id=0,
                  encoder_valid=[1]*4, encoder_count=[0]*4, applied_duty_pct=[0]*4) for t in stamps]
    return imus, wheels


def test_stationary_bias():
    result = stationary_capture(*capture(), 1)
    assert result.gyro_bias_rad_s == pytest.approx((.01, -.01, .02))
    assert min(result.gyro_variance_rad2_s2) >= 1e-7


@pytest.mark.parametrize("key,value", [
    ("valid", False), ("imu_identity", 0x68), ("boot_id", 3), ("publish_stamp_us", 0),
    ("gyro_rad_s", (0, 0, math.nan)), ("accel_m_s2", (3, 3, 10)),
    ("encoder_count", [0, 0, 1, 0]), ("state", 2), ("mcu_stamp_us", 1),
])
def test_bad_capture(key, value):
    imu, wheel = capture()
    setattr(imu[10] if hasattr(imu[10], key) else wheel[10], key, value)
    with pytest.raises(ValueError):
        stationary_capture(imu, wheel, 1)


def test_constant_rotation_is_not_bias():
    imu, wheel = capture()
    for m in imu:
        m.gyro_rad_s = (0, 0, .1)
    with pytest.raises(ValueError):
        stationary_capture(imu, wheel, 1)


def test_ros_fixed_arrays_are_safe_for_comparison_and_json():
    import json
    import numpy as np

    imu, wheel = capture()
    for w in wheel:
        w.encoder_count = np.array(w.encoder_count, dtype=np.int64)
    for m in imu:
        m.gyro_rad_s = np.array(m.gyro_rad_s, dtype=np.float32)
        m.accel_m_s2 = np.array(m.accel_m_s2, dtype=np.float32)
    result = stationary_capture(imu, wheel, 1)
    json.dumps([result.gyro_bias_rad_s, result.accel_mean_m_s2, result.z_up_aligned])
    wheel[-1].encoder_count[2] += 1
    with pytest.raises(ValueError, match="Wheel motion"):
        stationary_capture(imu, wheel, 1)
