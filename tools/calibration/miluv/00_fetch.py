#!/usr/bin/env python3
"""Step 0: fetch MILUV's UWB and Vicon CSVs without the images.

MILUV is one zip per experiment on figshare (1-13 GB each, 186 GB in all,
mostly images and bags). Its server accepts HTTP range requests, so this
reads each zip's directory and extracts only uwb_range.csv, mocap.csv and
timeshift.yaml (about 500 MB for all 36 experiments) into
~/datasets/miluv/data/<experiment>/, the devkit's layout. Copy the devkit's
config/uwb/anchors.yaml, config/uwb/tags.yaml and config/experiments.csv
(https://github.com/decargroup/miluv) to ~/datasets/miluv/config/.
Runs on the host (standard library only); an experiment is skipped once its
.done marker exists.

usage: 00_fetch.py                         (every experiment)
       00_fetch.py list FILE_ID            (a zip's members, images counted)
       00_fetch.py get FILE_ID OUT_DIR PATTERN [PATTERN ...]
"""
import fnmatch, io, os, sys, urllib.request, zipfile

class HttpFile(io.RawIOBase):
    def __init__(self, file_id):
        self.url = f"https://ndownloader.figshare.com/files/{file_id}"
        self.pos = 0
        self.size = int(self._get(0, 0, head=True))
    def _get(self, a, b, head=False):
        req = urllib.request.Request(self.url, headers={"Range": f"bytes={a}-{b}",
                                                        "User-Agent": "remote-zip-reader"})
        with urllib.request.urlopen(req, timeout=120) as r:
            if head:
                return r.headers["Content-Range"].split("/")[1]
            return r.read()
    def seekable(self): return True
    def readable(self): return True
    def tell(self): return self.pos
    def seek(self, off, whence=0):
        self.pos = {0: off, 1: self.pos + off, 2: self.size + off}[whence]
        return self.pos
    def read(self, n=-1):
        if n is None or n < 0: n = self.size - self.pos
        n = min(n, self.size - self.pos)
        if n <= 0: return b""
        data = self._get(self.pos, self.pos + n - 1)
        self.pos += len(data)
        return data
    def readinto(self, b):
        d = self.read(len(b)); b[:len(d)] = d; return len(d)

ARTICLE = 28386041   # figshare article of doi:10.25452/figshare.plus.28386041.v1
OUT = os.path.join(os.path.expanduser("~"), "datasets", "miluv", "data")
MEMBERS = ("*/uwb_range.csv", "*/mocap.csv", "*/timeshift.yaml")


def fetch_all():
    import json
    url = f"https://api.figshare.com/v2/articles/{ARTICLE}/files?page_size=100"
    req = urllib.request.Request(url, headers={"User-Agent": "remote-zip-reader"})
    files = json.load(urllib.request.urlopen(req, timeout=60))
    for f in files:
        name = f["name"][:-4]
        if name.endswith("_calib") or os.path.exists(os.path.join(OUT, name, ".done")):
            continue
        print("==", name, flush=True)
        sys.argv = ["", "get", str(f["id"]), OUT, *MEMBERS]
        main()
        open(os.path.join(OUT, name, ".done"), "w").close()


def main():
    if len(sys.argv) == 1:
        return fetch_all()
    cmd, fid = sys.argv[1], sys.argv[2]
    zf = zipfile.ZipFile(io.BufferedReader(HttpFile(fid), buffer_size=1 << 20))
    if cmd == "list":
        for i in zf.infolist():
            if not i.filename.lower().endswith((".jpg", ".jpeg", ".png")):
                print(f"{i.file_size:>12} {i.filename}")
        n_img = sum(i.filename.lower().endswith((".jpg", ".jpeg", ".png")) for i in zf.infolist())
        print(f"(+ {n_img} image files)")
    elif cmd == "get":
        out, pats = sys.argv[3], sys.argv[4:]
        for i in zf.infolist():
            if any(fnmatch.fnmatch(i.filename, p) for p in pats):
                dest = os.path.realpath(os.path.join(out, i.filename))
                if not dest.startswith(os.path.realpath(out) + os.sep):
                    print("skipped unsafe path", i.filename); continue
                os.makedirs(os.path.dirname(dest), exist_ok=True)
                with zf.open(i) as src, open(dest, "wb") as dst:
                    dst.write(src.read())
                print(f"{i.file_size:>12} {i.filename}")

if __name__ == "__main__":
    main()
