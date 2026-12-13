"""Printable manual fit comparison. Installed hand hardware excluded from the archive."""
import hashlib
from zipfile import ZipFile,ZipInfo,ZIP_DEFLATED

import numpy as np
from matplotlib.patches import Circle,Polygon,Rectangle

from hardware.cad import surface_check as audit
from robot.ledger import ROOT,hash_file
from robot.storage import Budget
from scripts import surface_readings
from scripts.backed_kit import INK,GREEN,MUTED,ORANGE,ICE
from scripts.cloth_report import plt,style,save

OUT=audit.OUT
KIT=OUT/"surface-kit.zip"
BOOK=ROOT/"hardware/surface.md"


def diagram():
    style()
    f=plt.figure(figsize=(297/25.4,210/25.4))
    a=f.add_axes([0,0,1,1])
    a.axis("off")
    a.set(xlim=(0,297),ylim=(0,210),aspect="equal")
    def text(x,y,s,size=9,color=INK,b=False,ha="left"):
        a.text(x,y,s,va="center",ha=ha,fontsize=size,color=color,weight="bold" if b else "normal")
    def line(x,y,u,v,c=MUTED,lw=.65,ls="-"):
        a.plot((x,u),(y,v),color=c,lw=lw,ls=ls)
    def box(x,y,w,h,fc,ec="none",lw=.8):
        a.add_patch(Rectangle((x,y),w,h,facecolor=fc,edgecolor=ec,lw=lw))
    box(0,180,297,30,INK)
    text(11,198,"A thin edge or a rounded end?",17,"white",True)
    text(11,187,"Manual test cheeks   /   Compare one matched pair at a time   /   All dimensions in mm",10,"white")
    text(286,198,"G5a   /   01",11,"white",True,"right")
    text(286,187,"UNPOWERED",10,"#a3e6d2",True,"right")
    text(11,170,"01    Shared front view",11,GREEN,True)
    text(138,170,"02    Side views   /   Match the inner faces",11,GREEN,True)
    x=14
    bottom=59
    p=[(0,84),(104,84),(104,14),(84,14),(84,0),(20,0),(20,14),(0,14)]
    a.add_patch(Polygon([(x+i,bottom+j) for i,j in p],fc=ICE,ec=INK,lw=1.))
    box(x+.2,bottom+14.2,103.6,43.6,"#a3e1d5")
    box(x+20.2,bottom+.2,63.6,15.,"#a3e1d5")
    for u in (31,101):
        a.add_patch(Circle((u,131),3.25,ec=INK,fc="white"))
        line(u,126,u,136,ls=":")
    line(23,131,109,131,ls=":")
    text(66,136,"70 centers",8,ha="center")
    text(66,123,"Ø6.5 through    /    12 from top",8.2,ha="center")
    line(14,151,118,151)
    for u in (14,118):
        line(u,146,u,154)
    text(66,156,"104",9,b=True,ha="center")
    line(34,54,98,54)
    for u in (34,98):
        line(u,51,u,56)
    text(66,49,"64",9,b=True,ha="center")
    text(66,97,"Rubber on the grip side",9,GREEN,True,"center")
    text(66,90,"44 high across the heel",8,ha="center")
    text(66,66,"14 projection",8,b=True,ha="center")
    line(123,59,123,143)
    for h in (59,143):
        line(121,h,125,h)
    text(128,101,"84",8,b=True,ha="center")
    for x,r in ((147,8),(213,2)):
        accent=GREEN if r==8 else ORANGE
        text(x+7,155,f"R{r}",11,accent,True,"center")
        def section(t):
            ang=np.linspace(np.pi,2.*np.pi,61)
            r0=r-t
            y=14.+(t if r==2 else 0.)
            curve=[(r+r0*np.cos(u),r+r0*np.sin(u)) for u in ang]
            if not t:
                return [(0.,58.),*curve,(2*r,13.),(2*r-1.,13.),(1.,58.)]
            return [(t,84.),*curve,(2*r-t,y),(16.-t,y),(16.-t,84.)]
        for t,col in ((0.,"#edb15b"),(1.,ICE)):
            pts=section(t)
            a.add_patch(Polygon([(x+i,bottom+j) for i,j in pts],fc=col,ec=INK,lw=.65))
        line(x+1,131,x+15,131,ls=":")
        line(x-3,55,x-3,119,GREEN,.6,":")
        text(x+19,137,"14 core",8.5,b=True)
        text(x+19,126,"1 cover",8.5)
        text(x+19,99,"Cut length",8)
        text(x+19,92,"78.6" if r==8 else "71.7",10,accent,True)
        text(x+19,74,"16 end" if r==8 else "4 end",8.5,accent,True)
        line(x+18,71,x+r,65,accent)
    text(137,50,"Orange marks the 1 mm wrap. Leave the upper back uncovered.",8,MUTED)
    box(0,0,297,42,ICE)
    text(11,34,"03    Slide by hand",10.5,GREEN,True)
    text(11,25,"Use two Ø6 × 180 smooth rods and four retained caps. Confirm both jaws slide freely.",9)
    text(11,17,"Check parallelism ≤0.5 and an opening ≤104. Keep the exposed backs outward.",9)
    text(11,9,"Stop for binding, loose covering or damage. Read the included procedure first.",9)
    line(232,19,282,19,INK,1.2)
    for x in np.arange(232,283,5):
        line(x,18,x,22 if (x-232)%10 else 25,INK,1.)
    text(257,32,"50 mm print check",8.6,b=True,ha="center")
    text(257,10,"100%   /   A4",8,MUTED,ha="center")
    return f


def files():
    items={"READ_FIRST.md":BOOK.read_bytes(),"readings.csv":surface_readings.blank().encode(),
           "guide.pdf":(OUT/"guide.pdf").read_bytes()}
    for r in (8,2):
        for ext in ("stl","step"):
            name=f"manual_R{r}.{ext}"
            items[name]=(OUT/name).read_bytes()
    items["SHA256SUMS"]="".join(f"{hashlib.sha256(data).hexdigest()}  {k}\n"
                                for k,data in sorted(items.items())).encode()
    return items


def verify():
    items=files()
    with ZipFile(KIT) as z:
        assert z.namelist()==sorted(items) and z.testzip() is None
        assert z.read("guide.pdf").startswith(b"%PDF-")
        assert all(z.read(k)==v for k,v in items.items())
    return hash_file(KIT)


def package():
    with Budget().reserve(60_000_000):
        audit.check(local=True)
        f=diagram()
        f.savefig(OUT/"guide.pdf",metadata=dict(CreationDate=None,ModDate=None))
        save(f,"surface_pair")
        data=files()
        temp=KIT.with_suffix(".tmp")
        with ZipFile(temp,"w") as zp:
            for name in sorted(data):
                zp.writestr(ZipInfo(name),data[name],compress_type=ZIP_DEFLATED)
        temp.replace(KIT)
        print(KIT.relative_to(ROOT),KIT.stat().st_size,verify())


if __name__=="__main__":
    package()
