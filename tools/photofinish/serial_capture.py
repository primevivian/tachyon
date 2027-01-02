from __future__ import annotations

import ctypes
import glob
import importlib
import os
import re
import select
import sys
import time
from collections.abc import Iterable, Iterator, Sequence
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any

from photofinish.models import CSV_HEADER, NO_LOG_DATA_MARKER, RunMetadata
from photofinish.parser import natural_sort_key

_ANSI_ESCAPE_RE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]")


class CaptureState(Enum):
    WAITING_HEADER = "waiting_header"
    READING_ROWS = "reading_rows"
    COMPLETE = "complete"
    NO_LOG_DATA = "no_log_data"
    TIMEOUT = "timeout"


@dataclass(frozen=True)
class CaptureResult:
    state: CaptureState
    header: str
    rows: tuple[str, ...]
    message: str = ""


def _clean_serial_line(raw: str) -> str:
    return _ANSI_ESCAPE_RE.sub("", raw).replace("\x00", "").strip()


def _is_valid_row(line: str) -> bool:
    parts = line.split(",")
    if len(parts) != 7:
        return False
    try:
        for part in parts:
            int(part.strip())
    except ValueError:
        return False
    return True


def extract_dump_from_lines(
    lines: Iterable[str | None],
    *,
    idle_ticks_to_finish: int = 1,
) -> CaptureResult:
    state = CaptureState.WAITING_HEADER
    header = ""
    rows: list[str] = []
    idle_ticks = 0

    for item in lines:
        if state is CaptureState.WAITING_HEADER:
            if item is None:
                continue
            cleaned = _clean_serial_line(item)
            if not cleaned:
                continue
            if cleaned.lower() == NO_LOG_DATA_MARKER:
                return CaptureResult(
                    state=CaptureState.NO_LOG_DATA,
                    header="",
                    rows=(),
                    message="Firmware reported 'no log data'.",
                )
            if cleaned == CSV_HEADER or cleaned.endswith(CSV_HEADER):
                header = CSV_HEADER
                state = CaptureState.READING_ROWS
                idle_ticks = 0
            continue

        if item is None:
            if rows:
                idle_ticks += 1
                if idle_ticks >= idle_ticks_to_finish:
                    return CaptureResult(
                        state=CaptureState.COMPLETE,
                        header=header,
                        rows=tuple(rows),
                    )
            continue

        cleaned = _clean_serial_line(item)
        if not cleaned:
            if rows:
                return CaptureResult(
                    state=CaptureState.COMPLETE,
                    header=header,
                    rows=tuple(rows),
                )
            continue

        if _is_valid_row(cleaned):
            rows.append(cleaned)
            idle_ticks = 0
        elif rows:
            return CaptureResult(
                state=CaptureState.COMPLETE,
                header=header,
                rows=tuple(rows),
            )

    if state is CaptureState.READING_ROWS and rows:
        return CaptureResult(
            state=CaptureState.COMPLETE,
            header=header,
            rows=tuple(rows),
        )

    return CaptureResult(
        state=CaptureState.TIMEOUT,
        header="",
        rows=(),
        message="Timed out waiting for telemetry dump.",
    )


def _list_windows_com_ports() -> list[str]:
    kernel32 = ctypes.windll.kernel32
    kernel32.QueryDosDeviceW.argtypes = [ctypes.c_wchar_p, ctypes.c_wchar_p, ctypes.c_uint32]
    kernel32.QueryDosDeviceW.restype = ctypes.c_uint32

    buf_size = 65536
    for _ in range(4):
        buf = ctypes.create_unicode_buffer(buf_size)
        count = kernel32.QueryDosDeviceW(None, buf, buf_size)
        if count > 0:
            raw = ctypes.wstring_at(buf, count)
            ports = [
                name
                for name in raw.split("\x00")
                if re.fullmatch(r"COM\d+", name, flags=re.IGNORECASE)
            ]
            ports.sort(key=natural_sort_key)
            return ports
        buf_size *= 2
    return []


def _load_optional_module(name: str) -> Any | None:
    try:
        return importlib.import_module(name)
    except ImportError:
        return None


def list_serial_ports() -> list[str]:
    list_ports = _load_optional_module("serial.tools.list_ports")
    if list_ports is not None:
        ports = [p.device for p in list_ports.comports()]
        ports.sort(key=natural_sort_key)
        return ports

    if sys.platform == "win32":
        return _list_windows_com_ports()

    patterns = (
        "/dev/ttyUSB*",
        "/dev/ttyACM*",
        "/dev/cu.usb*",
        "/dev/cu.SLAB_USBtoUART*",
    )
    found: set[str] = set()
    for pattern in patterns:
        found.update(glob.glob(pattern))
    return sorted(found, key=natural_sort_key)


def _iter_pyserial_lines(
    serial_mod: Any,
    port: str,
    baud: int,
    timeout_s: float,
    idle_gap_s: float,
) -> Iterator[str | None]:
    deadline = time.monotonic() + timeout_s
    with serial_mod.Serial(
        port=port,
        baudrate=baud,
        bytesize=8,
        parity="N",
        stopbits=1,
        timeout=idle_gap_s,
    ) as ser:
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            ser.timeout = min(idle_gap_s, remaining)
            raw = ser.readline()
            if not raw:
                yield None
                continue
            yield raw.decode("utf-8", errors="replace")


def _iter_posix_lines(
    port: str,
    baud: int,
    timeout_s: float,
    idle_gap_s: float,
) -> Iterator[str | None]:
    import termios

    baud_const = getattr(termios, f"B{baud}", None)
    if baud_const is None:
        raise ValueError(f"Unsupported POSIX baud rate: {baud}")

    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] &= ~(
            termios.IGNBRK
            | termios.BRKINT
            | termios.PARMRK
            | termios.ISTRIP
            | termios.INLCR
            | termios.IGNCR
            | termios.ICRNL
            | termios.IXON
        )
        attrs[1] = 0
        attrs[2] = (
            (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB))
            | termios.CS8
            | termios.CREAD
            | termios.CLOCAL
        )
        attrs[3] = 0
        attrs[4] = baud_const
        attrs[5] = baud_const
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)

        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                if buf:
                    yield buf.decode("utf-8", errors="replace")
                return
            ready, _, _ = select.select([fd], [], [], min(idle_gap_s, remaining))
            if not ready:
                if buf:
                    yield buf.decode("utf-8", errors="replace")
                    buf.clear()
                yield None
                continue
            chunk = os.read(fd, 4096)
            if not chunk:
                yield None
                continue
            buf.extend(chunk)
            while b"\n" in buf:
                line_bytes, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                yield line_bytes.decode("utf-8", errors="replace")
    finally:
        os.close(fd)


def _iter_win32_lines(
    port: str,
    baud: int,
    timeout_s: float,
    idle_gap_s: float,
) -> Iterator[str | None]:
    from ctypes import wintypes

    class DCB(ctypes.Structure):
        _fields_ = [
            ("DCBlength", wintypes.DWORD),
            ("BaudRate", wintypes.DWORD),
            ("fFlags", wintypes.DWORD),
            ("wReserved", wintypes.WORD),
            ("XonLim", wintypes.WORD),
            ("XoffLim", wintypes.WORD),
            ("ByteSize", wintypes.BYTE),
            ("Parity", wintypes.BYTE),
            ("StopBits", wintypes.BYTE),
            ("XonChar", ctypes.c_char),
            ("XoffChar", ctypes.c_char),
            ("ErrorChar", ctypes.c_char),
            ("EofChar", ctypes.c_char),
            ("EvtChar", ctypes.c_char),
            ("wReserved1", wintypes.WORD),
        ]

    class COMMTIMEOUTS(ctypes.Structure):
        _fields_ = [
            ("ReadIntervalTimeout", wintypes.DWORD),
            ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
            ("ReadTotalTimeoutConstant", wintypes.DWORD),
            ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
            ("WriteTotalTimeoutConstant", wintypes.DWORD),
        ]

    kernel32 = ctypes.windll.kernel32
    kernel32.CreateFileW.argtypes = [
        wintypes.LPCWSTR,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.LPVOID,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.HANDLE,
    ]
    kernel32.CreateFileW.restype = wintypes.HANDLE
    kernel32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
    kernel32.GetCommState.restype = wintypes.BOOL
    kernel32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
    kernel32.SetCommState.restype = wintypes.BOOL
    kernel32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
    kernel32.SetCommTimeouts.restype = wintypes.BOOL
    kernel32.ReadFile.argtypes = [
        wintypes.HANDLE,
        wintypes.LPVOID,
        wintypes.DWORD,
        ctypes.POINTER(wintypes.DWORD),
        wintypes.LPVOID,
    ]
    kernel32.ReadFile.restype = wintypes.BOOL
    kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
    kernel32.CloseHandle.restype = wintypes.BOOL

    device_path = port if port.startswith("\\\\.\\") else f"\\\\.\\{port}"
    generic_rw = 0x80000000 | 0x40000000
    open_existing = 3
    invalid_handle = ctypes.c_void_p(-1).value

    handle = kernel32.CreateFileW(device_path, generic_rw, 0, None, open_existing, 0, None)
    if handle == invalid_handle or not handle:
        raise OSError(f"Could not open Windows serial port '{port}'")

    try:
        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        if not kernel32.GetCommState(handle, ctypes.byref(dcb)):
            raise OSError(f"GetCommState failed for '{port}'")
        dcb.BaudRate = baud
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        dcb.fFlags = 0x0001
        if not kernel32.SetCommState(handle, ctypes.byref(dcb)):
            raise OSError(f"SetCommState failed for '{port}'")

        timeouts = COMMTIMEOUTS(
            ReadIntervalTimeout=50,
            ReadTotalTimeoutMultiplier=0,
            ReadTotalTimeoutConstant=max(50, int(idle_gap_s * 1000)),
            WriteTotalTimeoutMultiplier=0,
            WriteTotalTimeoutConstant=500,
        )
        if not kernel32.SetCommTimeouts(handle, ctypes.byref(timeouts)):
            raise OSError(f"SetCommTimeouts failed for '{port}'")

        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        read_buf = ctypes.create_string_buffer(4096)
        bytes_read = wintypes.DWORD(0)

        while True:
            if time.monotonic() >= deadline:
                if buf:
                    yield buf.decode("utf-8", errors="replace")
                return
            ok = kernel32.ReadFile(handle, read_buf, 4096, ctypes.byref(bytes_read), None)
            if not ok:
                raise OSError(f"ReadFile failed on '{port}'")
            if bytes_read.value == 0:
                if buf:
                    yield buf.decode("utf-8", errors="replace")
                    buf.clear()
                yield None
                continue
            buf.extend(read_buf.raw[: bytes_read.value])
            while b"\n" in buf:
                line_bytes, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                yield line_bytes.decode("utf-8", errors="replace")
    finally:
        kernel32.CloseHandle(handle)


def iter_serial_lines(
    port: str,
    baud: int = 115200,
    timeout_s: float = 30.0,
    idle_gap_s: float = 0.4,
) -> Iterator[str | None]:
    serial_mod = _load_optional_module("serial")
    if serial_mod is not None:
        yield from _iter_pyserial_lines(serial_mod, port, baud, timeout_s, idle_gap_s)
        return

    if os.name == "posix":
        yield from _iter_posix_lines(port, baud, timeout_s, idle_gap_s)
        return
    if sys.platform == "win32":
        yield from _iter_win32_lines(port, baud, timeout_s, idle_gap_s)
        return
    raise RuntimeError(f"Unsupported platform for stdlib serial capture: {sys.platform}")


def capture_from_port(
    port: str,
    baud: int = 115200,
    timeout_s: float = 30.0,
) -> CaptureResult:
    return extract_dump_from_lines(iter_serial_lines(port, baud=baud, timeout_s=timeout_s))


def next_run_path(runs_dir: Path, prefix: str = "run") -> Path:
    pattern = re.compile(rf"^{re.escape(prefix)}_(\d+)\.(txt|csv)$", flags=re.IGNORECASE)
    max_num = 0
    if runs_dir.is_dir():
        for entry in runs_dir.iterdir():
            if not entry.is_file():
                continue
            match = pattern.match(entry.name)
            if match:
                max_num = max(max_num, int(match.group(1)))
    return runs_dir / f"{prefix}_{max_num + 1:03d}.txt"


def save_captured_run(
    path: Path,
    header: str,
    rows: Sequence[str],
    metadata: RunMetadata = RunMetadata(),
) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    output_lines: list[str] = []
    if metadata.captured_at:
        output_lines.append(f"# captured_at: {metadata.captured_at}")
    if metadata.port:
        output_lines.append(f"# port: {metadata.port}")
    if metadata.manual_end_mm is not None:
        output_lines.append(f"# manual_end_mm: {metadata.manual_end_mm:g}")
    if metadata.notes:
        output_lines.append(f"# notes: {metadata.notes}")
    output_lines.append(header)
    output_lines.extend(rows)
    path.write_text("\n".join(output_lines) + "\n", encoding="utf-8")
    return path
