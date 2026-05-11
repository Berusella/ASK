import pytest

from hand_model import GLFrame, Hand
from board_link import Snapshot
from hand_driver import SENSOR_TO_FINGER, apply_snapshot


def _make_hand() -> Hand:
    return Hand(GLFrame())


def _snap(curls, statuses=("O", "O", "O", "O"), cal_phase="A"):
    return Snapshot(
        curls=curls,
        statuses=statuses,
        cal_phase=cal_phase,
        connected=True,
        last_frame_ms=0,
    )


def test_mapping_is_m1_to_fore_m4_to_little():
    assert SENSOR_TO_FINGER == {0: 3, 1: 2, 2: 1, 3: 0}


def test_fully_open_sets_joints_to_open_limits():
    hand = _make_hand()
    apply_snapshot(hand, _snap((0, 0, 0, 0)))
    for i in range(4):
        assert hand.root[i] == pytest.approx(Hand._LIM_ROOT[0])
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[0])
        assert hand.second[i] == pytest.approx(Hand._LIM_SECOND[0])


def test_fully_closed_sets_joints_to_closed_limits():
    hand = _make_hand()
    apply_snapshot(hand, _snap((1000, 1000, 1000, 1000)))
    for i in range(4):
        assert hand.root[i] == pytest.approx(Hand._LIM_ROOT[1])
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[1])
        assert hand.second[i] == pytest.approx(Hand._LIM_SECOND[1])


def test_midpoint_interpolates_each_joint_linearly():
    hand = _make_hand()
    apply_snapshot(hand, _snap((500, 500, 500, 500)))
    for i in range(4):
        assert hand.root[i] == pytest.approx(
            (Hand._LIM_ROOT[0] + Hand._LIM_ROOT[1]) / 2
        )
        assert hand.first[i] == pytest.approx(
            (Hand._LIM_FIRST[0] + Hand._LIM_FIRST[1]) / 2
        )
        assert hand.second[i] == pytest.approx(
            (Hand._LIM_SECOND[0] + Hand._LIM_SECOND[1]) / 2
        )


def test_faulted_sensor_forces_its_finger_to_zero():
    hand = _make_hand()
    apply_snapshot(
        hand,
        _snap((1000, 1000, 1000, 1000), statuses=("O", "N", "O", "O")),
    )
    assert hand.root[2] == pytest.approx(Hand._LIM_ROOT[0])
    assert hand.first[2] == pytest.approx(Hand._LIM_FIRST[0])
    assert hand.second[2] == pytest.approx(Hand._LIM_SECOND[0])
    for i in (0, 1, 3):
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[1])


def test_uncalibrated_phase_forces_all_fingers_to_zero():
    hand = _make_hand()
    apply_snapshot(hand, _snap((500, 500, 500, 500), cal_phase="U"))
    for i in range(4):
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[0])


def test_open_capture_phase_forces_all_fingers_to_zero():
    hand = _make_hand()
    apply_snapshot(hand, _snap((500, 500, 500, 500), cal_phase="O"))
    for i in range(4):
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[0])


def test_mixed_phase_only_active_sensors_drive_their_fingers():
    hand = _make_hand()
    apply_snapshot(
        hand,
        _snap((1000, 0, 1000, 0), statuses=("O", "U", "O", "U"), cal_phase="M"),
    )
    assert hand.first[3] == pytest.approx(Hand._LIM_FIRST[1])
    assert hand.first[1] == pytest.approx(Hand._LIM_FIRST[1])
    assert hand.first[2] == pytest.approx(Hand._LIM_FIRST[0])
    assert hand.first[0] == pytest.approx(Hand._LIM_FIRST[0])


def test_thumb_is_not_touched():
    hand = _make_hand()
    hand.first[4] = 12.5
    hand.second[4] = 7.25
    apply_snapshot(hand, _snap((1000, 1000, 1000, 1000)))
    assert hand.first[4] == 12.5
    assert hand.second[4] == 7.25
