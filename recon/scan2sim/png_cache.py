"""깊이 · 신뢰도 png 를 한 번만 읽어 메모리에 둠 — 엔진이 한 번 도는 동안 변환 · 되돌아온 자리 재기 · 자세 보정 · 진단이 같은 장을 4 ~ 5 번 읽던 것
(experiments/engine_speed/README.md). 한 장 98 KB · 5,000장이면 1 GB. 상한(S2S_PNG_CACHE_MB, 기본 1536)을 넘으면 오래 안 쓴 것부터 버림. 스레드 안전.
read(path) 는 cv2.imread(path, IMREAD_UNCHANGED) 와 같은 값 (없거나 못 읽으면 None) — 돌려주는 배열은 여럿이 같이 쓰므로 쓰기 금지(writeable=False).
고쳐 쓰려면 .copy(). 파일이 바뀌면(크기 · 시각) 다시 읽음."""
import collections
import os
import threading

CACHE_MB = int(os.environ.get("S2S_PNG_CACHE_MB", "1536"))


def _is_child():
    import multiprocessing
    return multiprocessing.parent_process() is not None


CHILD = _is_child()                                             # 프로세스 풀의 자식이면 캐시에 담지 않음 (자식마다 캐시가 쌓이지 않게) — 값은 같음
_lock = threading.Lock()
_d = collections.OrderedDict()                                  # key → (stamp, array | None)
_bytes = 0
hits = misses = 0


def _stamp(path):
    try:
        st = os.stat(path)
        return st.st_size, st.st_mtime_ns
    except OSError:
        return None


def read(path):
    global _bytes, hits, misses
    if not path:
        return None
    if CHILD:
        import cv2
        return cv2.imread(path, cv2.IMREAD_UNCHANGED) if os.path.exists(path) else None
    key = os.path.normcase(os.path.abspath(path))
    stamp = _stamp(path)
    with _lock:
        got = _d.get(key)
        if got is not None and got[0] == stamp:
            _d.move_to_end(key)
            hits += 1
            return got[1]
    import cv2
    z = cv2.imread(path, cv2.IMREAD_UNCHANGED) if stamp is not None else None
    if z is not None:
        z.flags.writeable = False
    with _lock:
        misses += 1
        old = _d.pop(key, None)
        if old is not None and old[1] is not None:
            _bytes -= old[1].nbytes
        _d[key] = (stamp, z)
        if z is not None:
            _bytes += z.nbytes
        while _bytes > (CACHE_MB << 20) and len(_d) > 1:
            _, (_, v) = _d.popitem(last=False)
            if v is not None:
                _bytes -= v.nbytes
    return z


def clear():
    global _bytes, hits, misses
    with _lock:
        _d.clear()
        _bytes = hits = misses = 0


def stats():
    with _lock:
        return dict(entries=len(_d), mb=round(_bytes / 2 ** 20, 1), hits=hits, misses=misses)
