#!/usr/bin/env python3
"""Fetch a subset of the LAMM test data (Google Drive test_data.zip, 10.5 GB) with
HTTP range requests, without downloading the whole archive.

  python3 fetch_test_data.py OUT_DIR [--step 4] [--sessions 0,1,2] [--no-mdetector]

Map-merging part: every STEP-th scan of each KITTI00 session (renumbered 1..n),
with the matching lines of <s>.txt and truth/<s>.txt; original scan indices are
written to <s>.idx so results can be compared with KITTI00 ground truth.
Moving-object-removal part (HeLiPR, 500 scans, ~116 MB): downloaded entirely.
"""
import argparse, concurrent.futures as cf, os, struct, sys, urllib.request, zlib

URL = ("https://drive.usercontent.google.com/download?"
       "id=1DyetPhHNZJRRJph7Z9ayS0PqnKOUcev6&export=download&confirm=t")
UA = {"User-Agent": "curl/7.81.0"}


def get(a, b):
    for attempt in range(5):
        try:
            req = urllib.request.Request(URL, headers=dict(UA, Range=f"bytes={a}-{b}"))
            d = urllib.request.urlopen(req, timeout=120).read()
            if len(d) == b - a + 1:
                return d
        except Exception as e:  # noqa
            err = e
    raise RuntimeError(f"range {a}-{b} failed")


def total_size():
    req = urllib.request.Request(URL, headers=dict(UA, Range="bytes=0-0"))
    r = urllib.request.urlopen(req, timeout=60)
    return int(r.headers["Content-Range"].split("/")[1])


def central_directory(size):
    tail = get(size - 65536, size - 1)
    i = tail.rfind(b"PK\x06\x06")  # zip64 end of central dir
    if i >= 0:
        cd_size, cd_off = struct.unpack("<QQ", tail[i + 40:i + 56])
    else:
        i = tail.rfind(b"PK\x05\x06")
        cd_size, cd_off = struct.unpack("<II", tail[i + 12:i + 20])
    cd = get(cd_off, cd_off + cd_size - 1)
    entries, p = {}, 0
    while p < len(cd) and cd[p:p + 4] == b"PK\x01\x02":
        method, = struct.unpack("<H", cd[p + 10:p + 12])
        csize, usize = struct.unpack("<II", cd[p + 20:p + 28])
        nlen, elen, clen = struct.unpack("<HHH", cd[p + 28:p + 34])
        off, = struct.unpack("<I", cd[p + 42:p + 46])
        name = cd[p + 46:p + 46 + nlen].decode()
        extra = cd[p + 46 + nlen:p + 46 + nlen + elen]
        q = 0
        while q < len(extra):
            hid, hlen = struct.unpack("<HH", extra[q:q + 4])
            if hid == 1:
                vals, k = extra[q + 4:q + 4 + hlen], 0
                if usize == 0xFFFFFFFF: usize, = struct.unpack("<Q", vals[k:k + 8]); k += 8
                if csize == 0xFFFFFFFF: csize, = struct.unpack("<Q", vals[k:k + 8]); k += 8
                if off == 0xFFFFFFFF: off, = struct.unpack("<Q", vals[k:k + 8]); k += 8
            q += 4 + hlen
        entries[name] = (method, csize, usize, off)
        p += 46 + nlen + elen + clen
    return entries


def fetch(entries, name):
    method, csize, usize, off = entries[name]
    hdr = get(off, off + 29)
    nlen, elen = struct.unpack("<HH", hdr[26:30])
    start = off + 30 + nlen + elen
    data = get(start, start + csize - 1) if csize else b""
    if method == 8:
        data = zlib.decompress(data, -15)
    assert len(data) == usize, name
    return data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--step", type=int, default=4)
    ap.add_argument("--sessions", default="0,1,2")
    ap.add_argument("--no-mdetector", action="store_true")
    ap.add_argument("-j", type=int, default=8)
    a = ap.parse_args()
    E = central_directory(total_size())
    print(f"[fetch] archive has {len(E)} entries", flush=True)
    jobs = []  # (zip name, output path)
    out = os.path.join(a.out, "test_data")
    for d in ("pose_correct", "truth"):
        os.makedirs(os.path.join(out, d), exist_ok=True)
    for s in [int(x) for x in a.sessions.split(",")]:
        poses = fetch(E, f"test_data/{s}.txt").decode().splitlines()
        truth = fetch(E, f"test_data/truth/{s}.txt").decode().splitlines()
        keep = list(range(1, len(poses) + 1, a.step))
        os.makedirs(os.path.join(out, str(s)), exist_ok=True)
        with open(os.path.join(out, f"{s}.txt"), "w") as f:
            f.write("\n".join(poses[i - 1] for i in keep) + "\n")
        with open(os.path.join(out, "truth", f"{s}.txt"), "w") as f:
            f.write("\n".join(truth[i - 1] for i in keep) + "\n")
        with open(os.path.join(out, f"{s}.idx"), "w") as f:
            f.write("\n".join(str(i) for i in keep) + "\n")
        for n, i in enumerate(keep, 1):
            jobs.append((f"test_data/{s}/{i}.pcd", os.path.join(out, str(s), f"{n}.pcd")))
    if not a.no_mdetector:
        md = os.path.join(out, "M-Detector")
        for d in ("pcd", "once_save", "twice_save"):
            os.makedirs(os.path.join(md, d), exist_ok=True)
        jobs.append(("test_data/M-Detector/pose.txt", os.path.join(md, "pose.txt")))
        for n in E:
            if n.startswith("test_data/M-Detector/pcd/") and n.endswith(".pcd"):
                jobs.append((n, os.path.join(md, "pcd", os.path.basename(n))))
    todo = [(n, p) for n, p in jobs if not (os.path.exists(p) and os.path.getsize(p) == E[n][2])]
    tot = sum(E[n][1] for n, _ in todo)
    print(f"[fetch] {len(jobs)} files, {len(todo)} to download ({tot/1e6:.0f} MB compressed)", flush=True)

    def work(job):
        n, p = job
        d = fetch(E, n)
        with open(p + ".part", "wb") as f:
            f.write(d)
        os.replace(p + ".part", p)
    with cf.ThreadPoolExecutor(a.j) as ex:
        for k, _ in enumerate(ex.map(work, todo), 1):
            if k % 100 == 0 or k == len(todo):
                print(f"[fetch] {k}/{len(todo)}", flush=True)
    print("[fetch] done", flush=True)


if __name__ == "__main__":
    sys.exit(main())
