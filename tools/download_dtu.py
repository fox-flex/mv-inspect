"""Download two objects of the DTU benchmark into data/dtu: photos, cameras, precise scans, and what other methods made of them.

    python3 tools/download_dtu.py

All of it is in one zip file of 6.9 GB. The server sends any part of a file on request, so only the 542 MB that are needed are
fetched: the zip's table of contents first, then single files. Safe to re-run: complete files are skipped.
"""
import io
import re
import struct
import sys
import urllib.request
import zipfile
import zlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

URL = "https://roboimagedata2.compute.dtu.dk/data/MVS/SampleSet.zip"
OUT = Path(__file__).resolve().parent.parent / "data/dtu"
NEEDED = (r"Rectified/scan[16]/rect_\d+_3_r5000\.png"  # light 3: the most even one, used by the benchmark
          r"|Calibration/cal18/pos_\d+\.txt|Points/stl/.*\.ply|Points/(furu|tola)/.*\.ply|ObsMask/(ObsMask[16]_10|Plane[16])\.mat")


def part(start, end):
    request = urllib.request.Request(URL, headers={"Range": f"bytes={start}-{end - 1}"})
    with urllib.request.urlopen(request, timeout=120) as answer:
        if answer.status != 206:
            sys.exit("the server does not send parts of the file any more")
        return answer.read()


def table_of_contents():
    """The zip's list of files is at its end. Python reads it from a file that is empty everywhere else."""
    with urllib.request.urlopen(urllib.request.Request(URL, method="HEAD"), timeout=60) as answer:
        size = int(answer.headers["Content-Length"])
    end = part(size - (1 << 20), size)

    class Tail(io.BytesIO):  # the last megabyte, at its place in the whole file
        def seek(self, to, whence=0):
            return super().seek(to - (size - len(end)) if whence == 0 else to, whence) + (size - len(end))

        def tell(self):
            return super().tell() + size - len(end)

    return zipfile.ZipFile(Tail(end)).infolist()


def fetch(info):
    path = OUT / info.filename.split("MVS Data/")[1]
    if path.exists() and path.stat().st_size == info.file_size:
        return
    raw = part(info.header_offset, info.header_offset + 30 + len(info.filename) + 2000 + info.compress_size)
    skip = 30 + sum(struct.unpack("<HH", raw[26:30]))  # header, name and extra field come first
    data = raw[skip:skip + info.compress_size]
    if info.compress_type == zipfile.ZIP_DEFLATED:
        data = zlib.decompress(data, -15)
    if zlib.crc32(data) != info.CRC:
        raise OSError(f"{info.filename} arrived damaged, please run this again")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


if __name__ == "__main__":
    files = [f for f in table_of_contents() if re.search(f"MVS Data/({NEEDED})$", f.filename)]
    print(f"{len(files)} files, {sum(f.compress_size for f in files) / 1e6:.0f} MB", flush=True)
    with ThreadPoolExecutor(6) as pool:
        list(pool.map(fetch, files))
    print("done")
