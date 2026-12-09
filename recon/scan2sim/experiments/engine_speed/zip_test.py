"""촬영 zip: 압축 방식 · 작은 파일 풀기 속도(스레드 1 · 8) · 풀지 않고 메모리로 읽기 · rgb.mp4 하나만 풀기.
python zip_test.py <촬영 zip> <임시 폴더>  (임시 폴더는 끝에 지움)"""
import zipfile, time, os, shutil, sys
from concurrent.futures import ThreadPoolExecutor
Z, D = sys.argv[1], sys.argv[2]
z = zipfile.ZipFile(Z); allinfo = z.infolist(); info = [i for i in allinfo if not i.filename.endswith("/") and "depth" in i.filename][:6000]
print("파일", len(allinfo), "압축 방식", {i.compress_type for i in info}, "(0 = 저장만)", "깊이 한 장 평균", sum(i.file_size for i in info) // len(info), "bytes", flush=True)
fix = lambda n: n.replace("\\", "/")
for nt in (1, 8):
    shutil.rmtree(D, ignore_errors=True); os.makedirs(D); t = time.time(); zs = [zipfile.ZipFile(Z) for _ in range(nt)]
    def one(a):
        k, i = a; p = os.path.join(D, fix(i.filename)); os.makedirs(os.path.dirname(p), exist_ok=True)
        with zs[k % nt].open(i) as s, open(p, "wb") as d: shutil.copyfileobj(s, d, 1 << 20)
    with ThreadPoolExecutor(nt) as ex: list(ex.map(one, enumerate(info)))
    print(f"스레드 {nt}: {len(info)}장 풀기 {time.time() - t:.1f} s = {1000 * (time.time() - t) / len(info):.2f} ms/장", flush=True)
t = time.time(); data = [z.read(i) for i in info[:2000]]; print(f"2000장을 풀지 않고 메모리로: {time.time() - t:.2f} s", flush=True)
mp4 = [i for i in allinfo if i.filename.endswith("rgb.mp4")]
if mp4:
    t = time.time()
    with z.open(mp4[0]) as s, open(os.path.join(D, "v.mp4"), "wb") as d: shutil.copyfileobj(s, d, 1 << 22)
    print(f"rgb.mp4 {mp4[0].file_size // 1_000_000} MB 만 풀기: {time.time() - t:.1f} s", flush=True)
shutil.rmtree(D, ignore_errors=True)
