from types import SimpleNamespace
from karv2_base.imu_timing import ImuTiming


def test_stage_rates_and_reboot():
    t = ImuTiming()
    for i in range(1, 11):
        msg = SimpleNamespace(boot_id=8, mcu_stamp_us=i*50000, sample_seq=i*5,
                              publish_stamp_us=i*50000+3000)
        t.add(msg, i*50000+7000, i*50000+7200 if i % 2 else 0)
    report = t.report(510000)
    assert report["imu_acquisition_hz"] == 100
    assert report["imu_sample_to_publish_ms"] == 3
    assert report["imu_receive_hz"] == report["imu_publish_hz"] == 20
    assert report["imu_filtered_hz"] == 10 and report["imu_filter_rejections"] == 5
    assert report["imu_rx_age_ms"] == 3 and report["imu_receive_jitter_ms"] == 0
    msg.boot_id += 1
    t.add(msg, 520000, 520100)
    assert "imu_receive_hz" not in t.report(521000)
