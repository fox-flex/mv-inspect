"""Download MOADv2 scans (photos, shipped poses, CAD, MOAD's own mesh) into data/moad.

Safe to re-run: files that are already complete are skipped.

    python3 tools/download.py atb1_bar-16mm/pose-a atb1_gear-large/pose-a
"""
import socket
import sys
import urllib.request
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import quote, urlencode

BUCKET = "https://moadv2.s3.amazonaws.com/"
OUT = Path(__file__).resolve().parent.parent / "data/moad"
NS = {"s3": "http://s3.amazonaws.com/doc/2006-03-01/"}


def list_files(prefix):
    """(key, size) of every file under a prefix of the public bucket (one page holds 1000, a scan has 360)."""
    page = ET.fromstring(urllib.request.urlopen(BUCKET + "?" + urlencode({"list-type": 2, "prefix": prefix})).read())
    return [(c.find("s3:Key", NS).text, int(c.find("s3:Size", NS).text)) for c in page.findall("s3:Contents", NS)]


def fetch(file):
    key, size = file
    path = OUT / key
    if path.exists() and path.stat().st_size == size:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    part = path.with_name(path.name + ".part")
    urllib.request.urlretrieve(BUCKET + quote(key), part)
    part.rename(path)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    socket.setdefaulttimeout(30)
    for scan in sys.argv[1:]:
        obj = scan.split("/")[0]
        files = list_files(f"{scan}/DSLR/")
        if not files:
            sys.exit(f"{scan}: no such scan in MOADv2")
        for more in (f"{scan}/transforms.json", f"{obj}/cad/", f"{obj}/fused/{obj.split('_', 1)[1]}_mesh.ply", f"{obj}/fused/obj/"):
            files += list_files(more)
        print(f"{scan}: {len(files)} files, {sum(size for _, size in files) / 1e9:.2f} GB", flush=True)
        with ThreadPoolExecutor(8) as pool:
            list(pool.map(fetch, files))
        print(f"{scan}: done", flush=True)
