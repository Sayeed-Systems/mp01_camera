"""Behavioral tests for the pure hang-detection helper."""

from mp01_camera.hang_watchdog import find_newly_hung_rigs


class TestFindNewlyHungRigs:
    def test_nothing_in_flight_finds_nothing(self):
        assert find_newly_hung_rigs({}, now=100.0, timeout_s=5.0, already_handled=set()) == []

    def test_below_timeout_is_not_hung(self):
        in_flight = {"front": 98.0}  # 2s in flight
        result = find_newly_hung_rigs(in_flight, now=100.0, timeout_s=5.0, already_handled=set())
        assert result == []

    def test_at_or_above_timeout_is_hung(self):
        in_flight = {"front": 95.0}  # exactly 5s in flight
        result = find_newly_hung_rigs(in_flight, now=100.0, timeout_s=5.0, already_handled=set())
        assert result == ["front"]

    def test_already_handled_rig_is_not_reported_again(self):
        in_flight = {"front": 90.0}  # 10s in flight, well past timeout
        result = find_newly_hung_rigs(
            in_flight, now=100.0, timeout_s=5.0, already_handled={"front"}
        )
        assert result == []

    def test_multiple_rigs_only_hung_ones_reported(self):
        in_flight = {"front": 95.0, "rear": 99.0}  # 5s vs 1s in flight
        result = find_newly_hung_rigs(in_flight, now=100.0, timeout_s=5.0, already_handled=set())
        assert result == ["front"]
