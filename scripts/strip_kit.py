"""Produce and verify a local F39m hand-fit package. Never write bench readings."""
import csv
import hashlib
import io
from zipfile import ZipFile,ZipInfo,ZIP_DEFLATED

from matplotlib.patches import Polygon,Rectangle
from robot.ledger import ROOT,hash_file
from robot.storage import Budget
from hardware.cad import strip_spec as s,strip_audit
from scripts.cloth_report import style,plt,save

OUT=strip_audit.OUT
KIT=OUT/"strip-kit.zip"
BOOK=ROOT/"hardware/cad/strip.md"
INK="#183343"
GREEN="#087067"
MUTED="#516679"
ORANGE="#b14b17"
ICE="#e9f0f4"


def diagram():
    style()
    fig=plt.figure(figsize=(297/25.4,210/25.4))
    ax=fig.add_axes([0,0,1,1])
    ax.axis("off")
    ax.set(xlim=(0,297),ylim=(0,210),aspect="equal")
    def tx(x,y,t,z=9,c=INK,b=False,ha="left",**kw):
        ax.text(x,y,t,ha=ha,va="center",fontsize=z,color=c,
                weight="bold" if b else "normal",**kw)
    def box(x,y,w,h,fc,ec="none",lw=.85):
        ax.add_patch(Rectangle((x,y),w,h,ec=ec,fc=fc,lw=lw))
    def line(x,y,u,v,c=MUTED,lw=.7,ls="-"):
        ax.plot([x,u],[y,v],color=c,lw=lw,ls=ls)
    def dim(x,y,x1,y1,t):
        ax.annotate("",(x,y),(x1,y1),arrowprops=dict(arrowstyle="<->",color=MUTED,
                    shrinkA=0,shrinkB=0,lw=.75,mutation_scale=8))
        tx(.5*(x+x1),.5*(y+y1),t,8.5,MUTED,True,"center",
           rotation=90 if x==x1 else 0,bbox=dict(facecolor="white",edgecolor="none",pad=1.6))
    def panel(x,y,label,title):
        box(x,y-2.6,7,5.2,GREEN)
        tx(x+3.5,y,label,8,"white",True,"center")
        tx(x+10,y,title,10,INK,True)
    def table(x,y,w,offsets,head,rows,highlight):
        box(x,y-3.3,w,6.6,ICE)
        for j,labels in enumerate([head,*rows]):
            cy=y-6.5*j
            if j:
                line(x,cy-3.2,x+w,cy-3.2,"#cddae0",.45)
            for i,(dx,v) in enumerate(zip(offsets,labels,strict=True)):
                tx(x+dx,cy,v,8,highlight.get(j,INK) if not i else INK,j==0 or not i)
    box(0,205,297,5,GREEN)
    tx(11,196,"Follower fit strip",18,INK,True)
    tx(11,187,"Unpowered comparison    /    Keep the cap loose. Use one test block at a time.",10,MUTED)
    tx(286,196,"F39m     •     01",11,GREEN,True,"right")
    tx(286,187,"All dimensions in mm    /    Do not scale the drawing",9,MUTED,False,"right")
    line(11,181,286,181)
    panel(11,174,"1","Top view    /    cap removed")
    x0,y0,factor=77.,48.,2.5
    def pos(x,y):
        return (x0+factor*x,y0+factor*y)
    def prism(loop,ec,fc):
        ax.add_patch(Polygon([pos(x,y) for x,y in loop],closed=True,fc=fc,ec=ec,lw=1.))
    prism(s.BOARD,INK,ICE)
    box(27.25,48.25,7,99.4,"#cadbe3")
    box(119.8,48.25,7,104.5,"#cadbe3")
    tracks=list(s.channels())
    for i,ch in enumerate(tracks):
        mark=GREEN if i%2 else MUTED
        prism(s.slot(ch),mark,"white")
        yy=pos(0,ch["center"])[1]
        tx(23,yy,ch["label"],10,mark,True,"right")
        tx(131,yy,f'{ch["center"]:.0f}',8,MUTED)
        line(25,yy,129,yy,"#9bafba",.55,"--")
        t=ch["thickness"]
        box(*pos(9.-t*.5,ch["center"]-2.4),factor*t,factor*4.8,
            GREEN if i%2 else "#90a6b6")
    line(77,44,77,155,MUTED,.6,"-.")
    line(27,46,27,39)
    line(127,46,127,39)
    dim(27,41,127,41,"40.00")
    line(25,48,11,48)
    line(30,153,11,153)
    dim(13,48,13,153,"42.00")
    line(29.5,150.5,35,160)
    tx(36,161,"2 × 2 datum cut on strip and cap",8.5,MUTED)
    tx(131,149,"Y",8,MUTED,True)
    tx(131,48,"0",8,MUTED)
    tx(76,33,"Centerline at X = 0      /      +X right, +Y up, +Z toward you",8.5,MUTED,False,"center")
    panel(148,174,"2","Mirrored channels    /    from X = 0")
    table(148,165,138,[1,18,45,67,90,113],["Slot","Shoe","Y","Head","End","Inner"],
          [[c["label"],"Long" if k%2 else "Old",f'{c["center"]:.2f}',f'{c["head"]:.5f}',
             f'{c["end"]:.5f}',f'{c["inner"]:.2f}'] for k,c in enumerate(tracks)],{2:GREEN,4:GREEN})
    tx(148,131,"Head and end are the positive X limits of the neck and pocket.",8.5)
    tx(148,125,"Pocket width 4.90. Neck extends up 1.70 and down by Inner.",8.5)
    panel(148,114,"3","Section along X through B")
    x,y,m=162.,84.,2.7
    box(x,y,40*m,s.BASE*m,ICE,INK)
    for dx,w,h in ((0.,3.,5.3),(3.,17.-tracks[1]["end"],5.1),
                   (20.+tracks[1]["end"],17.-tracks[1]["end"],5.1),(37.,3.,5.3)):
        box(x+dx*m,y+s.BASE*m,w*m,h*m,ICE,INK)
    box(x,y+7.*m,40*m,2.*m,"#b8d9d4",INK)
    box(x+28.25*m,y+1.7*m,1.5*m,5.18*m,GREEN,INK)
    tx(x+20*m,y+8.*m,"Loose cap   2.00",8,INK,True,"center")
    tx(x+16*m,y+4.4*m,"Closed depth   5.30",8,INK,True,"center")
    tx(148,79,"Floor 1.70    /    Side rails 3.00 wide × 7.00 high    /    Web top 6.80",8.4)
    panel(148,69,"4","Loose blocks in test orientation")
    table(148,60,138,[1,41,57,73,90],["Block","X","Y","Z","Check"],
          [[name.replace("_"," ").title(),*(f"{d:.2f}" for d in v),label] for (name,v),label in
           zip(s.BLOCKS.items(),("A and C","B and D","Stay out","Clear","Touch","Lift 0.15"),strict=True)],
          {2:GREEN,3:ORANGE,6:ORANGE})
    tx(11,24,"The three thin blocks print flat.",10,GREEN,True)
    tx(11,17,"Stand them on edge with the narrow dimension along X.",9)
    line(11,11,286,11)
    tx(11,6,"Fit only    /    No springs or drive    /    Witness position X = +9 shown in all four slots",8,MUTED)
    tx(286,6,"HUMANOID     •     HAND DEVELOPMENT",8,INK,True,"right")
    return fig


def readings():
    buffer=io.StringIO()
    w=csv.writer(buffer,lineterminator="\n")
    w.writerow(["copy","slot","side","test","block","nominal_x_mm","nominal_y_mm","nominal_z_mm",
        "observed_x_mm","observed_y_mm","observed_z_mm","pocket_width_mm","closed_depth_mm",
        "instrument_uncertainty_mm","cap_lift_mm","smooth_round_trips_of_5","stopped","notes"])
    for ch in s.channels():
        for side in ("-X","+X"):
            for name in ("depth_short","depth_flush","depth_reject","wide_reject","old_shoe","long_shoe"):
                use=(name=="old_shoe")==(ch["label"] in "AC")
                mode=("primary" if use else "cross") if name.endswith("shoe") else "control"
                w.writerow(["",ch["label"],side,mode,name,*s.BLOCKS[name],*([""]*10)])
    return buffer.getvalue().encode()


def files():
    strip_audit.check(local=True)
    data={name:(OUT/name).read_bytes() for key in ["strip","cap",*s.BLOCKS]
          for name in [key+".stl",key+".step"]}
    data.update({"guide.md":BOOK.read_bytes(),"strip.pdf":(OUT/"strip.pdf").read_bytes(),
                 "measurements.csv":readings(),"checks.json":(OUT/"checks.json").read_bytes()})
    data["SHA256SUMS"]="".join(f"{hashlib.sha256(data[k]).hexdigest()}  {k}\n" for k in sorted(data)).encode()
    return data


def verify():
    items=files()
    with ZipFile(KIT) as z:
        assert z.testzip() is None and z.namelist()==sorted(items)
        for name,v in items.items():
            assert z.read(name)==v
        assert z.read("strip.pdf").startswith(b"%PDF-")
    return hash_file(KIT)


def package():
    with Budget().reserve(16_000_000):
        strip_audit.check(local=True)
        fig=diagram()
        fig.savefig(OUT/"strip.pdf",metadata=dict(CreationDate=None,ModDate=None))
        save(fig,"strip")
        payload=files()
        temp=KIT.with_suffix(".tmp")
        with ZipFile(temp,"w") as zp:
            for name in sorted(payload):
                zp.writestr(ZipInfo(name),payload[name],compress_type=ZIP_DEFLATED)
        temp.replace(KIT)
        print(KIT.relative_to(ROOT),KIT.stat().st_size,verify())


if __name__=="__main__":
    package()
