#!/usr/bin/env python3
"""Download single KITTI odometry sequences without the full 85 GB archive.

Reads the index of the remote zip with HTTP range requests, then fetches only
the scans of the requested sequence. Resumable: finished scans are skipped.

  python3 download_kitti.py 04
  python3 download_kitti.py 07 --count 400
"""
import argparse, io, struct, time, urllib.request, zipfile, zlib
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

BASE = "https://s3.eu-central-1.amazonaws.com/avg-kitti/"
VELO = BASE + "data_odometry_velodyne.zip"


def fetch(url, start, end, tries=6):
    for k in range(tries):
        try:
            req = urllib.request.Request(url, headers={"Range": f"bytes={start}-{end}"})
            data = urllib.request.urlopen(req, timeout=60).read()
            if len(data) == end - start + 1:
                return data
        except Exception as e:
            err = e
        else:
            err = "short read"
        time.sleep(2 * (k + 1))
    raise RuntimeError(f"range {start}-{end} failed: {err}")


class Remote(io.RawIOBase):
    def __init__(self, url):
        self.url, self.pos = url, 0
        req = urllib.request.Request(url, method="HEAD")
        self.size = int(urllib.request.urlopen(req, timeout=60).headers["Content-Length"])
    def seekable(self): return True
    def readable(self): return True
    def tell(self): return self.pos
    def seek(self, off, whence=0):
        self.pos = (0, self.pos, self.size)[whence] + off
        return self.pos
    def readinto(self, b):
        if self.pos >= self.size or not len(b): return 0
        end = min(self.pos + len(b), self.size) - 1
        data = fetch(self.url, self.pos, end)
        b[:len(data)] = data
        self.pos += len(data)
        return len(data)


def get_group(group, out):
    start = group[0].header_offset
    last = group[-1]
    end = last.header_offset + 30 + len(last.filename) + 256 + last.compress_size
    blob = fetch(VELO, start, end)
    for i in group:
        o = i.header_offset - start
        n, m = struct.unpack("<HH", blob[o + 26:o + 30])
        raw = blob[o + 30 + n + m:o + 30 + n + m + i.compress_size]
        data = raw if i.compress_type == 0 else zlib.decompress(raw, -15)
        if zlib.crc32(data) != i.CRC:
            raise RuntimeError("CRC mismatch " + i.filename)
        p = out / Path(i.filename).name
        t = p.with_suffix(".part"); t.write_bytes(data); t.rename(p)
    return len(group), len(blob)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence")
    ap.add_argument("--count", type=int, help="only the first N scans")
    ap.add_argument("--threads", type=int, default=6)
    ap.add_argument("--data", type=Path, default=Path(__file__).resolve().parents[1] / "data")
    a = ap.parse_args()
    seq = a.data / "sequences" / a.sequence
    out = seq / "velodyne"; out.mkdir(parents=True, exist_ok=True)
    poses = a.data / "poses"; poses.mkdir(exist_ok=True)

    for name, member, dst in (
        ("data_odometry_calib.zip", f"dataset/sequences/{a.sequence}/calib.txt", seq / "calib.txt"),
        ("data_odometry_calib.zip", f"dataset/sequences/{a.sequence}/times.txt", seq / "times.txt"),
        ("data_odometry_poses.zip", f"dataset/poses/{a.sequence}.txt", poses / f"{a.sequence}.txt")):
        if not dst.exists():
            z = zipfile.ZipFile(io.BytesIO(urllib.request.urlopen(BASE + name, timeout=120).read()))
            dst.write_bytes(z.read(member))

    z = zipfile.ZipFile(io.BufferedReader(Remote(VELO), 1 << 20))
    items = sorted((i for i in z.infolist()
                    if f"/{a.sequence}/velodyne/" in i.filename and i.filename.endswith(".bin")),
                   key=lambda i: i.filename)[:a.count]
    todo = [i for i in items if not (out / Path(i.filename).name).exists()]
    todo.sort(key=lambda i: i.header_offset)
    groups, cur = [], []
    for i in todo:   # contiguous runs of at most 4 scans
        if cur and (len(cur) == 4 or i.header_offset - cur[-1].header_offset > cur[-1].compress_size + 4096):
            groups.append(cur); cur = []
        cur.append(i)
    if cur: groups.append(cur)
    print(f"{len(items)} scans wanted, {len(todo)} to download", flush=True)
    done = size = 0; t0 = time.time()
    with ThreadPoolExecutor(a.threads) as ex:
        for f in as_completed([ex.submit(get_group, g, out) for g in groups]):
            n, b = f.result(); done += n; size += b
            print(f"{done}/{len(todo)}  {size/1e6:.0f} MB  {size/1e6/(time.time()-t0):.2f} MB/s", flush=True)
    print("complete:", len(list(out.glob("*.bin"))), "scans in", out)


if __name__ == "__main__":
    main()
