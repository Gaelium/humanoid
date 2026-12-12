"""Read-only public pendulum data. Verify content before parsing, never extract."""
from hashlib import sha256
from zipfile import ZipFile
from urllib.request import Request,urlopen
import json

from .storage import ROOT,Budget
from .ledger import hash_file

TAG="sts3215-12v-bam-data-v1"
ARCHIVE="feetech_sts3215_12V_raw.zip"
URL="https://github.com/T-K-233/bam/releases/download/"+TAG+"/"+ARCHIVE
SHA="435ddbcbb91d98009b7cc06f41b0f87f5fef2b9aa2fffb853d2cd660744876a3"
SIZE=3804200
PATH=ROOT/".local"/"references"/ARCHIVE


def fetch():
    if not PATH.exists():
        with urlopen(Request(URL,headers={"User-Agent":"robot-research"}),timeout=40) as r:
            data=r.read(SIZE+1)
        if len(data)!=SIZE or sha256(data).hexdigest()!=SHA:
            raise ValueError("Public data differ from release checksum")
        PATH.parent.mkdir(exist_ok=True,parents=True)
        with PATH.open("xb") as f:
            f.write(data)
    if hash_file(PATH)!=SHA:
        raise ValueError("Damaged motor data")


def logs():
    if hash_file(PATH)!=SHA:
        raise ValueError("Wrong pendulum data")
    with ZipFile(PATH) as z:
        for key in sorted(z.namelist()):
            if key.endswith(".json"):
                if z.getinfo(key).file_size>5_000_000:
                    raise ValueError("Oversized motor log")
                yield key,json.loads(z.read(key))


if __name__=="__main__":
    with Budget().reserve(19_000_000):
        fetch()
        print(ARCHIVE,SHA,sum(1 for _ in logs()),"JSON entries")
