"""Run the frozen plane-sheet method (A) unmodified, but hide the held-out keyframes (+-10) from its photo pool.
usage: python run_A.py <job> <out>"""
import sys, os, json, time, ctypes, ctypes.wintypes as wt
sys.dont_write_bytecode = True
COMMON = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, COMMON)
import vt
HELD = [int(x) for x in next((a[5:] for a in sys.argv if a.startswith("held=")), "0,79,1032,1278,1446,1650,1776").split(",")]
excl = set(k + j for k in HELD for j in range(-10, 11))
_orig = vt.view_pass
def view_pass(p, ch, cam, vids, depth_cache, *a, **kw):
    return _orig(p, ch, cam, [k for k in vids if k not in excl], depth_cache, *a, **kw)
if "--all-frames" not in sys.argv: vt.view_pass = view_pass
def peak_mb():
    class PMC(ctypes.Structure):
        _fields_ = [("cb", wt.DWORD), ("PageFaultCount", wt.DWORD)] + [(n, ctypes.c_size_t) for n in ("PeakWorkingSetSize", "WorkingSetSize", "QuotaPeakPagedPoolUsage", "QuotaPagedPoolUsage", "QuotaPeakNonPagedPoolUsage", "QuotaNonPagedPoolUsage", "PagefileUsage", "PeakPagefileUsage")]
    c = PMC(); c.cb = ctypes.sizeof(c)
    ctypes.windll.kernel32.GetCurrentProcess.restype = wt.HANDLE
    ctypes.windll.psapi.GetProcessMemoryInfo.argtypes = [wt.HANDLE, ctypes.POINTER(PMC), wt.DWORD]
    ctypes.windll.psapi.GetProcessMemoryInfo(ctypes.windll.kernel32.GetCurrentProcess(), ctypes.byref(c), c.cb)
    return round(c.PeakWorkingSetSize / 2**20)
t0 = time.time(); r = vt.run(sys.argv[1], sys.argv[2], log=lambda s: None)
r = {k: v for k, v in r.items() if k != "sheets"}; r["wall_s"] = round(time.time() - t0, 1); r["peak_mb"] = peak_mb()
json.dump(r, open(os.path.join(sys.argv[2], "run_A.json"), "w"), indent=1, ensure_ascii=False)
print(json.dumps(r, ensure_ascii=False))
