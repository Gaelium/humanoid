"""F41d. Exact native pixel placement on US letter. Passive inspection only."""
from hashlib import sha256
from pathlib import Path
from subprocess import run
import tempfile
import io
import json
import re
import zlib
from zipfile import ZIP_DEFLATED,ZipFile,ZipInfo

from PIL import Image
import numpy as np
from matplotlib.patches import Rectangle

from robot.ledger import ROOT,hash_file
from robot.storage import Budget
from scripts import track_pattern as track
from scripts.cloth_report import E,style,plt
from scripts.strip_kit import INK,GREEN,MUTED,ORANGE

OUT=ROOT/".local/fit/boards"
DATA=E/"reader_cards.json"
TEST="print-check.pdf"
BUNDLE="reader-fit.zip"
DPI=(600,1200)


def gray(dpi):
    signal,inside=track.pixels("screen",dpi)
    out=np.where(inside,signal*255,26).astype(np.uint8)
    assert set(np.unique(out))=={0,26,255}
    return out


def sheet():
    style()
    fig=plt.figure(figsize=(8.5,11.),dpi=120)
    fig.patch.set_facecolor("white")
    a=fig.add_axes([0,0,1,1],xlim=(0,8.5),ylim=(0,11))
    a.set_axis_off()
    def say(x,y,s,pt=9,c=INK,b=False,ha="left"):
        a.text(x,y,s,color=c,weight="bold" if b else "normal",fontsize=pt,ha=ha,va="center")
    a.add_patch(Rectangle((0,10.86),8.5,.14,fc=GREEN))
    say(.55,10.4,"Spring reader    /    print check",18,INK,True)
    say(7.95,10.4,"F41d     •     PASSIVE SAMPLE",8,GREEN,True,"right")
    say(.55,10.02,"Print at actual size on US letter. Disable page scaling, sharpening and image smoothing.",9.75,MUTED)
    say(.55,9.66,"An undistorted paper print can reject a pattern. It cannot establish infrared performance.",9.,MUTED)
    for i,(dpi,y) in enumerate(zip(DPI,(6.75,3.75),strict=True)):
        img=gray(dpi)
        for x,label in ((.75,"INPUT"),(5.75,"OUTPUT")):
            q=fig.add_axes([x/8.5,y/11.,2/8.5,2/11.])
            q.set_axis_off()
            q.imshow(img,interpolation="none",cmap="gray",vmin=0.,vmax=255.)
            # Physical orientation fiducials, outside the sampled field.
            for center,axis in ((x+1.,y+2.),(x+1.,y)):
                dy=.08 if axis>y else -.08
                a.plot([center,center],[axis,axis+dy],c=INK,lw=.85)
            for edge in (x,x+2.):
                a.plot([edge,edge+(-.08 if edge==x else .08)],[y+1.,y+1.],c=INK,lw=.85)
            say(x+1.,y+2.28,label,8.8,GREEN,True,"center")
        for yy,msg,s,c,b in ((1.56,f"{dpi:,} dpi",14,INK,True),(1.22,"Ordered halftone",9,GREEN,True),
                           (.91,f"{2*dpi:,} × {2*dpi:,} pixels",9,MUTED,False),
                           (.59,"Same phase both faces",8.6,INK,False),
                           (.32,"+Y right     /     +Z up",8.3,INK,False)):
            say(4.25,y+yy,msg,s,c,b,"center")
    say(.55,3.07,"Scale and concentricity",11.5,INK,True)
    say(.55,2.72,"Both dark squares should be 50.80 mm on each side. Check the line below in both print directions.",9,MUTED)
    say(.55,2.45,"Use the outside ticks to locate the center. Track radii are 19.8 and 22.8 mm, with ten periods.",9,MUTED)
    for i in range(11):
        x=.70+i*10/25.4
        a.plot([x,x],[1.89,2.04 if i%5==0 else 1.96],color=INK,lw=.85)
    a.plot([.70,.70+100/25.4],[1.89,1.89],color=INK,lw=.7)
    say(4.9,1.97,"100 mm",9,INK,True)
    say(.55,1.43,"Inspect for dropout, unwanted re-screening, seams, uneven pitch and shifted centers.",9,MUTED)
    say(.55,1.13,"Keep the samples flat and unpowered. Record paper, ink, native resolution and both scale errors.",9,MUTED)
    say(.55,.63,"DRY PRINT STUDY     /     Keep paper off rotating parts. Do not install these prints.",9,ORANGE,True)
    return fig


def raster_check(pdf,directory):
    # Matplotlib stores the native image bottom row first. Confirm both
    # rows and the compensating flip in the *actual* PDF graphics state.
    blob=pdf.read_bytes()
    calls=[]
    for start in re.finditer(rb"\nstream\r?\n",blob):
        try:
            body=zlib.decompress(blob[start.end():])
        except zlib.error:
            continue
        calls.extend(re.findall(rb"q 1 0 0 1 (\d+) (\d+) cm 144 0 0 -144 0 144 cm /I(\d+) Do Q",body))
    assert calls==[(b"54",b"486",b"1"),(b"414",b"486",b"2"),
                   (b"54",b"270",b"3"),(b"414",b"270",b"4")],calls
    run(["pdfimages","-png",str(pdf),str(directory/"r")],check=True)
    rows=[]
    images=sorted(directory.glob("r-*.png"))
    assert len(images)==4
    for dpi,path in zip((600,600,1200,1200),images,strict=True):
        array=gray(dpi)
        with Image.open(path) as img:
            loaded=np.asarray(img.convert("L"))
        if not np.array_equal(array,loaded[::-1]):
            raise ValueError(f"Unexpected pattern or resampling in {path.name}")
        rows.append(dict(dpi=dpi,n=2*dpi,pixels_sha256=sha256(loaded[::-1].tobytes()).hexdigest()))
    info=run(["pdfimages","-list",str(pdf)],check=True,capture_output=True,text=True).stdout
    scales=[tuple(int(s) for s in x.split()[12:14]) for x in info.splitlines()[2:]]
    assert scales==[(k,k) for k in (600,600,1200,1200)],scales
    return rows


def assets():
    return [OUT/TEST,OUT/"ring-600.png",OUT/"ring-1200.png",OUT/"opposed.step",OUT.parent/"optical"/"shoulder.step",
            OUT.parent/"optical"/"shoulder.stl",ROOT/"hardware/cad/readers.md",
            ROOT/"evidence/opposed.md",ROOT/"evidence/figures/opposed.svg"]


def write_bytes(f,data):
    if f.exists() and f.read_bytes()!=data:
        raise FileExistsError(f"Previous asset preserved at {f}")
    if not f.exists():
        f.write_bytes(data)


def archive(folder):
    pdf=folder/TEST
    fig=sheet()
    fig.savefig(pdf,metadata={"CreationDate":None,"ModDate":None})
    plt.close(fig)
    rows=raster_check(pdf,folder)
    for dpi in DPI:
        data=io.BytesIO()
        Image.fromarray(gray(dpi)).save(data,format="PNG",dpi=(dpi,dpi))
        write_bytes(OUT/f"ring-{dpi}.png",data.getvalue())
    write_bytes(OUT/TEST,pdf.read_bytes())
    content=io.BytesIO()
    with ZipFile(content,"w") as z:
        for p in assets():
            info=ZipInfo(p.name,date_time=(2026,12,13,0,0,0))
            z.writestr(info,p.read_bytes(),compress_type=ZIP_DEFLATED,compresslevel=7)
    write_bytes(OUT/BUNDLE,content.getvalue())
    files=[dict(path=str(f.relative_to(ROOT)),sha256=hash_file(f),bytes=f.stat().st_size)
           for f in [*assets(),OUT/BUNDLE]]
    entry=dict(patterns=rows,files=files,source={str(p.relative_to(ROOT)):hash_file(p)
                    for p in (Path(__file__),Path(track.__file__),Path(track.op.__file__))})
    write_bytes(DATA,(json.dumps(entry,indent=2)+"\n").encode())
    return entry


def verify(entry,local=False):
    for p,h in entry["source"].items():
        assert hash_file(ROOT/p)==h
    for i,(r,n) in enumerate(zip(entry["patterns"],(600,600,1200,1200),strict=True)):
        assert r["dpi"]==n and r["n"]==2*n
        assert r["pixels_sha256"]==entry["patterns"][i//2*2]["pixels_sha256"]
        if not i%2:
            assert r["pixels_sha256"]==sha256(gray(n).tobytes()).hexdigest()
    for f,row in zip([*assets(),OUT/BUNDLE],entry["files"],strict=True):
        assert str(f.relative_to(ROOT))==row["path"]
        if local or not row["path"].startswith(".local/"):
            assert hash_file(f)==row["sha256"] and f.stat().st_size==row["bytes"]
    if local:
        for dpi in DPI:
            with Image.open(OUT/f"ring-{dpi}.png") as img:
                assert np.array_equal(gray(dpi),np.asarray(img))
                np.testing.assert_allclose(img.info["dpi"],(dpi,dpi),atol=.02,rtol=0.)
        with ZipFile(OUT/BUNDLE) as z:
            assert z.namelist()==[f.name for f in assets()]
            for f in assets():
                assert z.read(f.name)==f.read_bytes()


if __name__=="__main__":
    with Budget().reserve(80_000_000),tempfile.TemporaryDirectory(dir=OUT) as wd:
        verify(archive(Path(wd)),True)
        print(OUT/BUNDLE,hash_file(OUT/BUNDLE))
