"""Launch Blender inside a fresh, network-disabled Windows AppContainer.

Only the private staging directory is granted to the package SID. The worker
gets read access to its inputs and write access to one pre-created STL. No
profile, job, or process handle is reused between candidate executions.
"""

import ctypes as c
import msvcrt
import os
import subprocess
import time
import uuid
from contextlib import ExitStack, contextmanager
from ctypes import wintypes as w
from pathlib import Path


kernel = c.WinDLL("kernel32", use_last_error=True)
userenv = c.WinDLL("userenv", use_last_error=True)
advapi = c.WinDLL("advapi32", use_last_error=True)
user = c.WinDLL("user32", use_last_error=True)
PTR = c.c_void_p
SIZE = c.c_size_t


class Capabilities(c.Structure):
    _fields_ = [("sid", PTR), ("capabilities", PTR), ("count", w.DWORD), ("reserved", w.DWORD)]


class SidAttributes(c.Structure):
    _fields_ = [("sid", PTR), ("attributes", w.DWORD)]


class SecurityAttributes(c.Structure):
    _fields_ = [("size", w.DWORD), ("descriptor", PTR), ("inherit", w.BOOL)]


class Startup(c.Structure):
    _fields_ = [
        ("cb", w.DWORD), ("reserved", PTR), ("desktop", w.LPWSTR), ("title", PTR),
        ("position_and_size", w.DWORD * 7), ("flags", w.DWORD),
        ("show", w.WORD), ("reserved_size", w.WORD), ("reserved2", PTR),
        ("stdin", w.HANDLE), ("stdout", w.HANDLE), ("stderr", w.HANDLE),
        ("attributes", PTR),
    ]


class Process(c.Structure):
    _fields_ = [("process", w.HANDLE), ("thread", w.HANDLE), ("pid", w.DWORD), ("tid", w.DWORD)]


class JobLimits(c.Structure):
    _fields_ = [
        ("process_time", c.c_int64), ("job_time", c.c_int64), ("flags", w.DWORD),
        ("minimum", SIZE), ("maximum", SIZE), ("active", w.DWORD), ("affinity", SIZE),
        ("priority", w.DWORD), ("scheduling", w.DWORD),
    ]


class ExtendedLimits(c.Structure):
    _fields_ = [("basic", JobLimits), ("io", c.c_uint64 * 6), ("memory", SIZE * 4)]


def _bind(lib, name, result, *args):
    fn = getattr(lib, name)
    fn.argtypes, fn.restype = args, result
    return fn


_create = _bind(userenv, "CreateAppContainerProfile", c.HRESULT,
                w.LPCWSTR, w.LPCWSTR, w.LPCWSTR, PTR, w.DWORD, PTR)
_delete = _bind(userenv, "DeleteAppContainerProfile", c.HRESULT, w.LPCWSTR)
_sid_string = _bind(advapi, "ConvertSidToStringSidW", w.BOOL, PTR, PTR)
_free_sid = _bind(advapi, "FreeSid", PTR, PTR)
_free = _bind(kernel, "LocalFree", PTR, PTR)
_job = _bind(kernel, "CreateJobObjectW", w.HANDLE, PTR, w.LPCWSTR)
_configure = _bind(kernel, "SetInformationJobObject", w.BOOL, w.HANDLE, c.c_int, PTR, w.DWORD)
_init = _bind(kernel, "InitializeProcThreadAttributeList", w.BOOL, PTR, w.DWORD, w.DWORD, PTR)
_update = _bind(kernel, "UpdateProcThreadAttribute", w.BOOL, PTR, w.DWORD, SIZE, PTR, SIZE, PTR, PTR)
_destroy = _bind(kernel, "DeleteProcThreadAttributeList", None, PTR)
_launch = _bind(kernel, "CreateProcessW", w.BOOL, w.LPCWSTR, w.LPWSTR, PTR, PTR,
                w.BOOL, w.DWORD, PTR, w.LPCWSTR, PTR, PTR)
_wait = _bind(kernel, "WaitForSingleObject", w.DWORD, w.HANDLE, w.DWORD)
_exit_code = _bind(kernel, "GetExitCodeProcess", w.BOOL, w.HANDLE, PTR)
_close = _bind(kernel, "CloseHandle", w.BOOL, w.HANDLE)
_desktop = _bind(user, "CreateDesktopW", w.HANDLE, w.LPCWSTR, PTR, PTR, w.DWORD, w.DWORD, PTR)
_close_desktop = _bind(user, "CloseDesktop", w.BOOL, w.HANDLE)
_descriptor = _bind(advapi, "ConvertStringSecurityDescriptorToSecurityDescriptorW",
                    w.BOOL, w.LPCWSTR, w.DWORD, PTR, PTR)
_derive = _bind(c.WinDLL("kernelbase", use_last_error=True), "DeriveCapabilitySidsFromName",
                w.BOOL, w.LPCWSTR, PTR, PTR, PTR, PTR)


def _check(ok):
    if not ok:
        raise c.WinError(c.get_last_error())
    return ok


@contextmanager
def _profile(root):
    name = "ArtiAgent." + uuid.uuid4().hex
    sid, string = PTR(), w.LPWSTR()
    with ExitStack() as stack:
        _create(name, name, name, None, 0, c.byref(sid))
        stack.callback(_delete, name)
        stack.callback(_free_sid, sid)
        _check(_sid_string(sid, c.byref(string)))
        stack.callback(_free, string)
        principal = "*" + string.value
        tool = Path(os.environ["SystemRoot"]) / "System32/icacls.exe"
        for file, options in (
            (root, ["/grant", principal + ":(OI)(CI)RX"]),
            (root / "result.stl", ["/grant", principal + ":W"]),
            (root / "result.stl", ["/setintegritylevel", "Low"]),
        ):
            subprocess.run([str(tool), str(file), *options], check=True, stdin=subprocess.DEVNULL,
                           capture_output=True, timeout=15, creationflags=subprocess.CREATE_NO_WINDOW)
        descriptor = PTR()
        acl = f"D:(A;;GA;;;OW)(A;;GA;;;{string.value})S:(ML;;NW;;;LW)"
        _check(_descriptor(acl, 1, c.byref(descriptor), None))
        stack.callback(_free, descriptor)
        security = SecurityAttributes(c.sizeof(SecurityAttributes), descriptor, False)
        desktop = _check(_desktop(name, None, None, 0, 0x10000000, c.byref(security)))
        stack.callback(_close_desktop, desktop)
        yield sid, name


@contextmanager
def _attributes(sid, handles):
    with ExitStack() as stack:
        # Registry reads are required by the Windows DLL loader in LPAC.
        groups, caps = c.POINTER(PTR)(), c.POINTER(PTR)()
        ng, nc = w.DWORD(), w.DWORD()
        _check(_derive("registryRead", c.byref(groups), c.byref(ng), c.byref(caps), c.byref(nc)))
        for array, count in ((groups, ng.value), (caps, nc.value)):
            stack.callback(_free, array)
            for i in range(count):
                stack.callback(_free, array[i])
        if nc.value != 1:
            raise RuntimeError("Windows could not resolve the registryRead capability")
        enabled = SidAttributes(caps[0], 4)
        job = _check(_job(None, None))
        stack.callback(_close, job)
        # Per-process CPU time, one process only, kill on last job handle close.
        limits = ExtendedLimits(JobLimits(process_time=150 * 10**7, active=1, flags=0x2 | 0x8 | 0x2000))
        _check(_configure(job, 9, c.byref(limits), c.sizeof(limits)))
        items = {
            0x20009: Capabilities(sid, c.addressof(enabled), 1, 0),
            0x2000F: w.DWORD(1),               # ALL_APPLICATION_PACKAGES opt-out (LPAC)
            0x2000E: w.DWORD(1),               # CHILD_PROCESS_RESTRICTED
            0x2000D: w.HANDLE(job),            # JOB_LIST, effective before any code runs
            0x20002: (w.HANDLE * 2)(*handles), # HANDLE_LIST, stdin and log only
        }
        size = SIZE()
        _init(None, len(items), 0, c.byref(size))
        if not size.value:
            raise c.WinError(c.get_last_error())
        attributes = c.create_string_buffer(size.value)
        _check(_init(attributes, len(items), 0, c.byref(size)))
        stack.callback(_destroy, attributes)
        for key, value in items.items():
            _check(_update(attributes, 0, key, c.byref(value), c.sizeof(value), None, None))
        yield c.addressof(attributes)


def run(cmd, root, log, timeout, max_bytes):
    windows = os.environ["SystemRoot"]
    env = dict(SystemRoot=windows, WINDIR=windows, PATH=windows + r"\System32",
               **{k: os.environ[k] for k in ("LOCALAPPDATA", "USERPROFILE", "APPDATA", "TEMP", "TMP")
                  if k in os.environ},
               HOME=str(root), PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1")
    block = c.create_unicode_buffer("".join(f"{k}={v}\0" for k, v in sorted(env.items())))
    with _profile(root) as (sid, desktop), open(os.devnull, "rb") as null:
        handles = [msvcrt.get_osfhandle(f.fileno()) for f in (null, log)]
        with _attributes(sid, handles) as attributes:
            startup = Startup(cb=c.sizeof(Startup), flags=subprocess.STARTF_USESTDHANDLES, desktop=desktop,
                              stdin=handles[0], stdout=handles[1], stderr=handles[1],
                              attributes=attributes)
            proc = Process()
            args = c.create_unicode_buffer(subprocess.list2cmdline(cmd))
            # A new console cannot initialize under LPAC. Blender is headless,
            # with only our explicit handles and an isolated, noninteractive desktop.
            flags = subprocess.DETACHED_PROCESS | 0x80000 | 0x400  # extended startup, Unicode
            try:
                for handle in handles:
                    os.set_handle_inheritable(handle, True)
                _check(_launch(cmd[0], args, None, None, True, flags, block, str(root),
                               c.byref(startup), c.byref(proc)))
            finally:
                for handle in handles:
                    os.set_handle_inheritable(handle, False)
            _close(proc.thread)
            try:
                deadline = time.monotonic() + timeout
                while True:
                    state = _wait(proc.process, 50)
                    if state == 0xFFFFFFFF:
                        raise c.WinError(c.get_last_error())
                    if max((root / "result.stl").stat().st_size, os.fstat(log.fileno()).st_size) > max_bytes:
                        raise RuntimeError("Isolated Blender output exceeded the size limit")
                    if state == 0:
                        code = w.DWORD()
                        _check(_exit_code(proc.process, c.byref(code)))
                        return code.value
                    if time.monotonic() >= deadline:
                        raise subprocess.TimeoutExpired(cmd, timeout)
            finally:
                _close(proc.process)
