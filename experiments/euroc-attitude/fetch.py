"""Retrieve only the IMU and Vicon data of the selected EuRoC zip."""
import argparse, hashlib, io, json, re, urllib.request, zipfile
from pathlib import Path
MIRROR="https://huggingface.co/datasets/pepijn223/euroc-mirror/resolve/d05bd6a/V1_01_easy.zip"
MEMBERS=["mav0/imu0/data.csv","mav0/imu0/sensor.yaml","mav0/vicon0/data.csv","mav0/vicon0/sensor.yaml"]
class Remote(io.RawIOBase):
    def __init__(self,url):
        super().__init__()
        self.url=url
        self.pos=0
        self.n=0
        self.block=1024*1024
        self.cache={}
        self.etag=None
        self.get(0,0)
    def get(self,a,b):
        # Distinct cache keys for each Range, while following ordinary signed redirects.
        q=urllib.request.Request(self.url+("&" if "?" in self.url else "?")+f"fetchrange={a}-{b}",
                                 headers={"Range":f"bytes={a}-{b}","Accept-Encoding":"identity","User-Agent":"Python-EuRoC-offline/1"})
        with urllib.request.urlopen(q,timeout=35) as r:
            header=r.headers.get("Content-Range","")
            m=re.fullmatch(r"bytes (\d+)-(\d+)/(\d+)",header)
            if r.status!=206 or not m or tuple(map(int,m.groups()[:2]))!=(a,b):
                raise OSError(f"server did not honor range ({r.status}) {header}")
            if self.n and self.n!=int(m[3]):
                raise OSError("archive size changed across reads")
            self.n=int(m[3])
            tag=r.headers.get("ETag")
            if self.etag and tag and self.etag!=tag:
                raise OSError("archive entity tag changed across reads")
            self.etag=tag or self.etag
            raw=r.read(b-a+2)
            if len(raw)!=b-a+1:
                raise OSError("short HTTP range")
            return raw
    def seekable(self):return True
    def readable(self):return True
    def tell(self):return self.pos
    def seek(self,offset,whence=0):
        self.pos=({0:0,1:self.pos,2:self.n}[whence])+offset
        if self.pos<0:raise OSError("invalid archive seek")
        return self.pos
    def read(self,n=-1):
        if n<0:n=self.n-self.pos
        n=min(n,self.n-self.pos)
        out=[]
        while n>0:
            origin=self.pos//self.block*self.block
            if origin not in self.cache:
                self.cache[origin]=self.get(origin,min(self.n,origin+self.block)-1)
            k=self.pos-origin
            v=self.cache[origin][k:k+n]
            out.append(v)
            self.pos+=len(v)
            n-=len(v)
        return b"".join(out)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dataset",type=Path,default=Path("data"))
    ap.add_argument("--zip",type=Path,default=None,help="locally obtained V1_01_easy ZIP")
    ap.add_argument("--url",default=MIRROR)
    a=ap.parse_args()
    remote=None if a.zip else Remote(a.url)
    prov=dict(dataset="ETH EuRoC MAV V1_01_easy",upstream_dataset="https://projects.asl.ethz.ch/datasets/euroc-mav/",
              source=str(a.zip) if a.zip else a.url,members={})
    if remote:
        prov.update(zip_length=remote.n,zip_range_etag=remote.etag)
    expected=json.loads(Path(__file__).with_name("input-sha256.json").read_text(encoding="utf-8"))
    files={}
    with zipfile.ZipFile(a.zip or remote) as z:
        for n in MEMBERS:
            found=[i for i in z.infolist() if i.filename==n or i.filename.endswith("/"+n)]
            if len(found)!=1 or not 0<found[0].file_size<8_000_000:
                raise ValueError("missing, ambiguous, or oversized member "+n)
            i=found[0]
            raw=z.read(i)
            digest=hashlib.sha256(raw).hexdigest()
            if digest!=expected[n]:
                raise ValueError("unexpected input SHA-256: "+n)
            files[n]=raw
            prov["members"][n]=dict(bytes=len(raw),crc32=f"{i.CRC:08x}",sha256=digest)
    for n,raw in files.items():
        p=a.dataset/n
        p.parent.mkdir(parents=True,exist_ok=True)
        p.write_bytes(raw)
        print(n,prov["members"][n],flush=True)
    (a.dataset/"provenance.json").write_text(json.dumps(prov,indent=2)+"\n",encoding="utf-8")

if __name__=="__main__":main()
