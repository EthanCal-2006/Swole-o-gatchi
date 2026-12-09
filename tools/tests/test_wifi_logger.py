"""tools/wifi_logger.py: one CSV per button session, readable by the analyzer."""
from swole.io import load_recording
from wifi_logger import SessionWriter


def session_lines(n=40, end="# APP END (session ended)"):
    yield "# APP START"
    yield "# acc_cal=none (send 'c' to calibrate)"
    yield "# APP TARE: hold the weight still for 3 s..."
    for i in range(n):
        yield f"D,{1000000 + 5000 * i},0.1000,0.2000,9.8100,0.00100,0.00200,0.00300"
        if i == 10:
            yield "# tare_start_s=0.000"
    yield "# REP 1  GOOD   travel 15.2 in (ref 12.4)  negative 1.17 s (ref 0.89)"
    yield end


def test_a_session_becomes_one_analyzable_csv(tmp_path):
    w = SessionWriter(tmp_path, "curl")
    assert w.feed("# STREAM hello from swole-o-gatchi") is None   # outside a session: ignored
    saved = [p for line in session_lines() if (p := w.feed(line))]
    assert [p.name for p in saved] == ["curl_01.csv"]
    rec = load_recording(saved[0])
    assert len(rec.t) == 40
    assert abs(rec.t[1] - 0.005) < 1e-9
    assert rec.acc[0][2] == 9.81
    assert rec.meta["label"] == "curl"
    assert rec.meta["source"] == "wifi"
    assert rec.meta["tare_start_s"] == "0.000"
    assert rec.meta["acc_cal"].startswith("none")
    text = saved[0].read_text()
    assert "# REP 1  GOOD" in text and "# APP END (session ended)" in text


def test_each_session_gets_the_next_number(tmp_path):
    w = SessionWriter(tmp_path, "curl")
    for _ in range(2):
        for line in session_lines():
            w.feed(line)
    assert sorted(p.name for p in tmp_path.glob("*.csv")) == ["curl_01.csv", "curl_02.csv"]


def test_auto_stop_metadata_is_kept(tmp_path):
    w = SessionWriter(tmp_path, "curl")
    lines = list(session_lines(end="# APP END (auto-stop)"))
    lines[-1:-1] = ["# auto_stop_s=0.150", "# auto_stop_reason=free fall for 0.20 s"]
    saved = [p for line in lines if (p := w.feed(line))]
    rec = load_recording(saved[0])
    assert rec.meta["auto_stop_s"] == "0.150"


def test_a_lost_connection_keeps_what_arrived(tmp_path):
    w = SessionWriter(tmp_path, "curl")
    for i, line in enumerate(session_lines()):
        if i == 30:
            break
        w.feed(line)
    path = w.close("connection lost")
    assert path is not None and path.exists()
    assert "# stream_lost=connection lost" in path.read_text()
    assert w.close("again") is None                     # nothing open any more


def test_a_session_cancelled_during_tare_is_not_kept(tmp_path):
    w = SessionWriter(tmp_path, "curl")
    for line in ["# APP START", "D,1,0,0,9.8,0,0,0", "# APP END (cancelled)"]:
        assert w.feed(line) is None
    assert list(tmp_path.glob("*.csv")) == []
