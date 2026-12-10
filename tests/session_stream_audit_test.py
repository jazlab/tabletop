from tabletop_py.utils.session_stream_audit import audit_export_streams


def test_reports_in_task_teensy_and_optitrack_gaps(tmp_path):
    (tmp_path / "tabletop_task_event.csv").write_text(
        "header.stamp.sec,header.stamp.nanosec,event_type\n1,0,1\n2,0,2\n"
    )
    (tmp_path / "teensy_sensor.csv").write_text(
        "header.stamp.sec,header.stamp.nanosec\n1,0\n1,10000000\n1,70000000\n2,0\n"
    )
    (tmp_path / "optitrack_frame_identity.csv").write_text(
        "header.stamp.sec,header.stamp.nanosec,received_count,native_frame_number\n"
        "1,0,25,99\n1,9000000,26,100\n1,27000000,27,102\n2,0,28,103\n"
    )
    roots = audit_export_streams(
        tmp_path, {"/teensy/sensor": 4, "/optitrack/frame_identity": 4}
    )["streams"]
    teensy = roots["/teensy/sensor"]["in_task"]
    assert (teensy["messages"], teensy["largest_header_gap_ns"]) == (
        3,
        60_000_000,
    )
    report = roots["/optitrack/frame_identity"]["in_task"]
    assert report["missing_native_ids"] == 1
    assert report["missing_received_counts"] == 0


def test_missing_terminal_outcome_does_not_certify_closeout(tmp_path):
    path = tmp_path / "tabletop_task_event.csv"
    path.write_text(
        "header.stamp.sec,header.stamp.nanosec,event_type\n1,0,1\n2,0,2\n"
    )
    assert (
        audit_export_streams(tmp_path, {})["task_boundaries"]["status"]
        == "unverified"
    )
    path.write_text(
        "header.stamp.sec,header.stamp.nanosec,event_type\n1,0,1\n1,999,16\n2,0,2\n"
    )
    assert (
        audit_export_streams(tmp_path, {})["task_boundaries"]["status"]
        == "checked"
    )
