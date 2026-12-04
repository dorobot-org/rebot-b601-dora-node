"""tools/run_real.sh: one Ctrl-C press reaches `dora run` as exactly one SIGINT (a stub dora, no dataflow)."""
import os
import signal
import subprocess
import sys
import textwrap
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "tools" / "run_real.sh"

STUB = textwrap.dedent(
    """\
    #!{python}
    # stub `dora`: records its argv, pgid/sid and every SIGINT; exits after the first one (like a node lowering)
    import os, signal, sys, time
    rec = os.environ["STUB_RECORD"]
    def log(line):
        with open(rec, "a") as f:
            f.write(line + "\\n")
    log("argv " + " ".join(sys.argv[1:]))
    log(f"session {{os.getsid(0)}} parent_session {{os.getsid(os.getppid())}}")
    got = []
    def on_int(sig, frame):
        got.append(time.time())
        log("SIGINT")
    signal.signal(signal.SIGINT, on_int)
    print("stub dora running", flush=True)
    end = time.time() + float(os.environ.get("STUB_RUN_S", "20"))
    while time.time() < end:
        if got and time.time() - got[0] > 1.0:  # 1 s of "exit lowering" after the first SIGINT
            sys.exit(0)
        time.sleep(0.02)
    sys.exit(int(os.environ.get("STUB_EXIT", "0")))
    """
)


@pytest.fixture
def stub(tmp_path):
    bindir = tmp_path / "bin"
    bindir.mkdir()
    dora = bindir / "dora"
    dora.write_text(STUB.format(python=sys.executable))
    dora.chmod(0o755)
    flow = tmp_path / "flow.gen.yml"
    flow.write_text("nodes: []\n")
    record = tmp_path / "record.txt"
    env = dict(os.environ, PATH=f"{bindir}:{os.environ['PATH']}", STUB_RECORD=str(record))
    return flow, record, env


def _wait_for(path, text, timeout=10.0):
    end = time.time() + timeout
    while time.time() < end:
        if path.exists() and text in path.read_text():
            return
        time.sleep(0.05)
    raise AssertionError(f"{text!r} not in {path}")


def test_burst_of_sigints_reaches_dora_once(stub, tmp_path):
    flow, record, env = stub
    log = tmp_path / "run.log"
    # its own session and process group, like a terminal's foreground job
    proc = subprocess.Popen(["bash", str(SCRIPT), str(flow), "--stop-after", "30s", "--log", str(log)],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            start_new_session=True)
    _wait_for(record, "session")
    _wait_for(log, "stub dora running")
    for _ in range(3):  # what one press sent in the terminal that showed the problem
        os.killpg(proc.pid, signal.SIGINT)
        time.sleep(0.25)
    out, _ = proc.communicate(timeout=15)
    lines = record.read_text().splitlines()
    assert lines[0] == f"argv run {flow} --stop-after 30s"
    session, parent_session = lines[1].split()[1], lines[1].split()[3]
    assert session != parent_session  # dora run is not in the terminal's session
    assert lines.count("SIGINT") == 1
    assert proc.returncode == 0
    assert "forwarded to dora run as one SIGINT" in out
    assert "SIGINT #2 ignored" in out and "SIGINT #3 ignored" in out
    assert "stub dora running" in log.read_text() and "dora run exited 0" in log.read_text()


def test_sigterm_and_sighup_take_the_same_path(stub):
    flow, record, env = stub
    proc = subprocess.Popen(["bash", str(SCRIPT), str(flow)], env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, start_new_session=True)
    _wait_for(record, "session")
    time.sleep(0.3)
    proc.send_signal(signal.SIGHUP)
    time.sleep(0.2)
    proc.send_signal(signal.SIGTERM)
    out, _ = proc.communicate(timeout=15)
    assert record.read_text().splitlines().count("SIGINT") == 1
    assert "SIGHUP: forwarded" in out and "SIGTERM #2 ignored" in out
    assert proc.returncode == 0


def test_exit_status_of_dora_run_is_returned(stub):
    flow, _, env = stub
    env = dict(env, STUB_RUN_S="0.3", STUB_EXIT="3")
    proc = subprocess.run(["bash", str(SCRIPT), str(flow)], env=env, capture_output=True, text=True, timeout=15)
    assert proc.returncode == 3
    assert "dora run exited 3" in proc.stderr


@pytest.mark.parametrize("args", [[], ["missing.gen.yml"], ["{flow}", "--log"]])
def test_usage_errors(stub, args):
    flow, record, env = stub
    args = [a.format(flow=flow) for a in args]
    proc = subprocess.run(["bash", str(SCRIPT), *args], env=env, capture_output=True, text=True, timeout=15)
    assert proc.returncode == 2
    assert not record.exists()  # dora never started
