import io
import os
import pty
import tarfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from px4_bench import firmware, server
from px4_bench.config import Config, DEFAULT_PROMPT
from px4_bench.console import SerialConsole
from px4_bench.safety import check_command

REPO = Path(__file__).resolve().parents[3]

RISCV_DUMP = """\
[boot] some earlier output 0x80001000
riscv_exception: EXCEPTION: Load access fault. MCAUSE: 0000000000000005, EPC: 0000000080012345, MTVAL: 0000000000000000
riscv_exception: Segmentation fault in commander (PID 42: commander)
dump_assert_info: Assertion failed panic: at file: :0 task: commander process: commander 0xc0001234
up_dump_register: EPC: 0000000080012345
up_dump_register: SP: 00000000c0100000 FP: 0000000000000000 TP: 0000000000000000 RA: 00000000c0004321
stack_dump: 0xc0100000: c0004400 00000000 ffffffff 80020000
"""


class FakeNsh:
    """Minimal NSH emulation on a pty: echoes input, answers commands, prints the Saluki prompt."""

    PROMPT = b"saluki> \x1b[K"

    def __init__(self, responses):
        self.master, slave = pty.openpty()
        self.slave_path = os.ttyname(slave)
        self.responses = responses
        self.received = bytearray()
        self._stop = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        line = b""
        while not self._stop:
            try:
                data = os.read(self.master, 1024)
            except OSError:
                return
            self.received += data
            for ch in data:
                ch = bytes([ch])
                if ch == b"\n":
                    cmd = line.decode()
                    line = b""
                    os.write(self.master, b"\r\n")
                    reply = self.responses.get(cmd)
                    if reply is None and cmd:
                        reply = f"nsh: {cmd}: command not found"
                    if reply == "<hang>":
                        continue
                    if reply:
                        os.write(self.master, reply.replace("\n", "\r\n").encode() + b"\r\n")
                    os.write(self.master, self.PROMPT)
                elif ch == b"\x03":
                    os.write(self.master, b"\r\n" + self.PROMPT)
                else:
                    line += ch
                    os.write(self.master, ch)

    def close(self):
        self._stop = True
        os.close(self.master)


@pytest.fixture
def nsh(tmp_path):
    fake = FakeNsh({"ver git": "FW git-hash: 06fcf5aa0fe825426dcba80a7c317bd1719f781c", "top": "<hang>",
                    "listener sensor_accel": "TOPIC: sensor_accel\n    x: 0.1\n    y: 0.2"})
    console = SerialConsole(fake.slave_path, 115200, DEFAULT_PROMPT, tmp_path)
    yield fake, console
    console.close()
    fake.close()


def test_exec_returns_output_between_echo_and_prompt(nsh):
    fake, console = nsh
    r = console.exec("listener sensor_accel", timeout=3)
    assert not r["timed_out"]
    assert r["output"] == "TOPIC: sensor_accel\n    x: 0.1\n    y: 0.2"
    r = console.exec("ver git", timeout=3)
    assert r["output"] == "FW git-hash: 06fcf5aa0fe825426dcba80a7c317bd1719f781c"
    assert console.buffer.log_path.read_bytes().count(b"saluki> ") >= 4


def test_exec_timeout_interrupts_with_ctrl_c(nsh):
    fake, console = nsh
    r = console.exec("top", timeout=0.5)
    assert r["timed_out"]
    for _ in range(50):
        if b"\x03" in fake.received:
            break
        time.sleep(0.02)
    assert b"\x03" in fake.received
    assert console.exec("ver git", timeout=3)["output"].startswith("FW git-hash:")


@pytest.mark.parametrize("cmd, blocked, confirm", [
    ("listener sensor_accel", False, False),
    ("param show SYS_*", False, False),
    ("param set SYS_AUTOSTART 4001", False, True),
    ("ver all; param save", False, True),
    ("motor_test test -m 1 -p 10", False, True),
    ("echo 1 > /fs/microsd/x", False, True),
    ("reboot -b", True, False),
    ("ver all\nparam set SYS_AUTOSTART 4001", True, False),
    ("ver all\rreboot", True, False),
    ("ver all\x03motor_test test", True, False),
])
def test_safety(cmd, blocked, confirm):
    b, c = check_command(cmd)
    assert bool(b) == blocked
    assert bool(c) == confirm


def test_console_write_requires_confirmation_for_fragments(monkeypatch):
    console = Mock()
    console.buffer.offset = 0
    bench = server.Bench.__new__(server.Bench)
    bench.cfg = SimpleNamespace(extra_confirm_patterns=[])
    bench.get_console = Mock(return_value=console)
    monkeypatch.setattr(server, "get_bench", lambda: bench)

    write = server.console_write.__wrapped__
    assert write("param ", newline=False)["status"] == "rejected"
    console.write.assert_not_called()
    assert write("param ", newline=False, confirm=True)["status"] == "ok"
    console.write.assert_called_once_with(b"param ")


@pytest.mark.parametrize("path", ["/fs/log; reboot", "/fs/log\nparam save", "-h", "/fs/$HOME"])
def test_fetch_file_rejects_shell_metacharacters(path, monkeypatch):
    get_bench = Mock()
    monkeypatch.setattr(server, "get_bench", get_bench)
    assert server.fetch_file.__wrapped__(path)["status"] == "error"
    get_bench.assert_not_called()


def test_fetch_file_accepts_plain_path(tmp_path, monkeypatch):
    shell = Mock()
    shell.exec.return_value = {"output": "contents", "timed_out": False}
    bench = SimpleNamespace(cfg=SimpleNamespace(log_dir=tmp_path), shell=Mock(return_value=shell))
    monkeypatch.setattr(server, "get_bench", lambda: bench)
    result = server.fetch_file.__wrapped__("/fs/microsd/log-1.txt")
    shell.exec.assert_called_once_with("cat /fs/microsd/log-1.txt", 60.0)
    assert Path(result["local_path"]).read_text() == "contents\n"


def test_auto_transport_falls_back_to_uart_on_mavlink_failure(caplog):
    bench = server.Bench.__new__(server.Bench)
    bench.get_mav = Mock(side_effect=RuntimeError("no heartbeat"))
    console = object()
    bench.get_console = Mock(return_value=console)
    assert bench.shell("auto") is console
    assert "no heartbeat" in caplog.text
    with pytest.raises(RuntimeError, match="no heartbeat"):
        bench.shell("mavlink")
    bench.get_console.return_value = None
    with pytest.raises(RuntimeError, match="no heartbeat"):
        bench.shell("auto")


@pytest.mark.skipif(not hasattr(tarfile, "data_filter"), reason="safe extraction is unavailable")
def test_prepare_artifact_rejects_unsafe_archive_and_retries(tmp_path):
    archive = tmp_path / "symbols.tar.gz"
    cfg = Config(repo=tmp_path, log_dir=tmp_path / "logs")

    def make_archive(name):
        data = b"symbol data"
        with tarfile.open(archive, "w:gz") as tar:
            info = tarfile.TarInfo(name)
            info.size = len(data)
            tar.addfile(info, io.BytesIO(data))

    make_archive("../escaped")
    with pytest.raises(tarfile.FilterError):
        firmware.prepare_artifact(cfg, str(archive))
    assert not (tmp_path / "escaped").exists()
    assert not (cfg.log_dir / "artifacts" / "symbols").exists()

    make_archive("symbols.elf")
    extracted = firmware.prepare_artifact(cfg, str(archive))
    assert (extracted / "symbols.elf").read_bytes() == b"symbol data"


def test_prepare_artifact_requires_safe_extraction(tmp_path, monkeypatch):
    archive = tmp_path / "symbols.tar.gz"
    archive.touch()
    cfg = Config(repo=tmp_path, log_dir=tmp_path / "logs")
    monkeypatch.delattr(tarfile, "data_filter", raising=False)
    with pytest.raises(RuntimeError, match="safe archive extraction"):
        firmware.prepare_artifact(cfg, str(archive))
    assert not cfg.log_dir.exists()


def test_crash_extraction_and_addresses():
    text = "noise\n" * 100 + RISCV_DUMP + "saluki> \n"
    dump = firmware.extract_crash(text)
    assert dump.splitlines()[0].startswith("noise") and "stack_dump" in dump
    assert firmware.crash_tasks(dump) == ["commander"]
    registers, candidates = firmware.crash_addresses(dump, 100)
    assert ("EPC", "0000000080012345") in registers
    assert ("RA", "00000000c0004321") in registers
    assert "c0004400" in candidates and "80020000" in candidates
    assert "ffffffff" not in candidates and "0000000000000000" not in candidates
    assert firmware.extract_crash("all good\nsaluki> ") is None


def test_parse_addr2line():
    out = ("0x0000000080012345: px4_main at /px4-firmware/sources/src/foo.cpp:12\n"
           " (inlined by) run at /px4-firmware/sources/src/bar.cpp:34\n"
           "0x00000000c0004400: ?? ??:0\n")
    parsed = firmware.parse_addr2line(out)
    assert parsed["80012345"][1].startswith("(inlined by)")
    assert parsed["c0004400"][0].startswith("??")


def test_run_process_output_and_timeout():
    rc, out = firmware.run_process(["sh", "-c", "echo hello; echo err >&2"], timeout=10)
    assert rc == 0 and "hello" in out and "err" in out
    t0 = time.monotonic()
    rc, out = firmware.run_process(["sleep", "30"], timeout=0.5)
    assert rc is None and "timeout" in out and time.monotonic() - t0 < 10


def test_parse_ver_git_hash():
    assert firmware.parse_ver_git_hash("HW arch: SSRC_SALUKI_PI\nPX4 git-hash: 98ea2bb98ebd44de6e838c00a0a570f9b1d53110\n"
                                       "OS git-hash: af99d1f223c31419345f8ba02d2136864d190961") == \
        "98ea2bb98ebd44de6e838c00a0a570f9b1d53110"
    assert firmware.parse_ver_git_hash("FW git-hash: 06fcf5aa0fe8") == "06fcf5aa0fe8"
    assert firmware.parse_ver_git_hash("OS git-hash: af99d1f223c3") is None


def test_resolve_target():
    assert firmware.resolve_target(REPO, "saluki-pi") == "ssrc_saluki-pi_default"
    assert firmware.resolve_target(REPO, "saluki-v3_flat") == "ssrc_saluki-v3_flat"
    assert firmware.resolve_target(REPO, "ssrc_salukini_default") == "ssrc_salukini_default"
    with pytest.raises(ValueError):
        firmware.resolve_target(REPO, "no-such-board")


def test_build_accepts_noop_incremental_build(tmp_path, monkeypatch):
    px4 = tmp_path / "ssrc_saluki-pi_default.px4"
    px4.write_bytes(b"image")
    os.utime(px4, (1, 1))
    cfg = SimpleNamespace(repo=REPO, log_dir=tmp_path, docker_image="img", build_timeout=10)
    monkeypatch.setattr(firmware, "docker_image_exists", lambda image: True)
    monkeypatch.setattr(firmware, "target_info", lambda cfg, target: SimpleNamespace(
        px4_file=str(px4), to_dict=lambda: {}))
    monkeypatch.setattr(firmware, "docker_run", lambda *a, **k: (0, "ninja: no work to do.\n"))
    result = firmware.build(cfg, "saluki-pi")
    assert result["status"] == "ok" and not result["image_rebuilt"]
    monkeypatch.setattr(firmware, "docker_run", lambda *a, **k: (2, "FAILED: foo.o\n"))
    assert firmware.build(cfg, "saluki-pi")["status"] == "failed"


def test_console_read_offset_matches_returned_text(monkeypatch):
    from px4_bench import console as console_mod
    buffer = console_mod.StreamBuffer()
    buffer.append(b"line 1\n")
    clean = console_mod.clean_text

    def clean_while_reader_appends(data):
        buffer.append(b"line 2\n")
        return clean(data)

    monkeypatch.setattr(console_mod, "clean_text", clean_while_reader_appends)
    bench = SimpleNamespace(get_console=lambda: SimpleNamespace(buffer=buffer, error=""))
    monkeypatch.setattr(server, "get_bench", lambda: bench)
    first = server.console_read.__wrapped__(since=0)
    assert first["text"] == "line 1"
    monkeypatch.setattr(console_mod, "clean_text", clean)
    assert server.console_read.__wrapped__(since=first["next_offset"])["text"] == "line 2"


@pytest.mark.parametrize("reply, booted", [("<hang>", False), ("NuttShell (NSH)", True)])
def test_reboot_ignores_prompt_printed_before_reboot(tmp_path, monkeypatch, reply, booted):
    fake = FakeNsh({"reboot": reply})
    console = SerialConsole(fake.slave_path, 115200, DEFAULT_PROMPT, tmp_path)
    try:
        bench = SimpleNamespace(console=console, mav=None, cfg=SimpleNamespace(boot_timeout=1),
                                shell=lambda transport: console)
        monkeypatch.setattr(server, "get_bench", lambda: bench)
        assert server.reboot.__wrapped__(transport="uart")["prompt_seen"] is booted
    finally:
        console.close()
        fake.close()


VER_ALL = ("PX4 git-hash: 98ea2bb98ebd44de6e838c00a0a570f9b1d53110\n"
           "Build date: Thu Dec 10 12:34:04 2026\nBuild variant: default\n")


def test_verify_identity_requires_flashed_image(tmp_path):
    cfg = Config(repo=tmp_path, log_dir=tmp_path / "logs")
    px4 = tmp_path / "ssrc_saluki-pi_default.px4"
    px4.write_bytes(b"image 1")
    info = SimpleNamespace(target="ssrc_saluki-pi_default", git_hash="98ea2bb98ebd44de6e838c00a0a570f9b1d53110",
                           build_time=1796906044, px4_file=str(px4))

    def verify():
        return firmware.verify_identity(info, VER_ALL, firmware.load_flash_record(cfg))

    assert verify()["verification"] == "commit-only" and not verify()["match"]
    firmware.save_flash_record(cfg, px4, second_partition=False)
    assert verify()["verification"] == "image" and verify()["match"]
    px4.write_bytes(b"image 2, rebuilt from working-tree edits")
    assert verify()["verification"] == "commit-only"
    firmware.clear_flash_record(cfg)
    firmware.save_flash_record(cfg, px4, second_partition=False)
    info.build_time += 1
    assert verify()["verification"] == "mismatch"
