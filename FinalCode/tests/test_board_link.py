from board_link import Snapshot, parse_frame


def test_parse_valid_frame():
    snap = parse_frame("A,0,742,1000,15,OOON,A")
    assert snap is not None
    assert snap.curls == (0, 742, 1000, 15)
    assert snap.statuses == ("O", "O", "O", "N")
    assert snap.cal_phase == "A"


def test_parse_strips_trailing_crlf():
    snap = parse_frame("A,0,0,0,0,UUUU,U\r\n")
    assert snap is not None
    assert snap.cal_phase == "U"


def test_parse_rejects_wrong_prefix():
    assert parse_frame("READY") is None
    assert parse_frame("B,0,0,0,0,OOOO,A") is None


def test_parse_rejects_wrong_field_count():
    assert parse_frame("A,0,0,0,OOOO,A") is None      # 6 fields (missing one curl)
    assert parse_frame("A,0,0,0,0,0,OOOO,A") is None  # 8 fields (extra field)


def test_parse_rejects_non_numeric_curl():
    assert parse_frame("A,0,foo,0,0,OOOO,A") is None


def test_parse_rejects_out_of_range_curl():
    assert parse_frame("A,-1,0,0,0,OOOO,A") is None
    assert parse_frame("A,0,1001,0,0,OOOO,A") is None


def test_parse_rejects_bad_status_length():
    assert parse_frame("A,0,0,0,0,OOO,A") is None
    assert parse_frame("A,0,0,0,0,OOOOO,A") is None


def test_parse_rejects_unknown_status_char():
    assert parse_frame("A,0,0,0,0,OOOZ,A") is None


def test_parse_rejects_unknown_cal_phase():
    assert parse_frame("A,0,0,0,0,OOOO,X") is None


def test_parse_empty_or_partial_line():
    assert parse_frame("") is None
    assert parse_frame("A,") is None


def test_snapshot_is_frozen():
    snap = parse_frame("A,1,2,3,4,OOOO,A")
    try:
        snap.curls = (0, 0, 0, 0)  # type: ignore[misc]
    except Exception:
        return
    raise AssertionError("Snapshot should be frozen")
