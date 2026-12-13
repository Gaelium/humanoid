"""F41a. Passive fit sheet, geometry and local empty measurement record."""
import csv
import hashlib
import io
from zipfile import ZipFile,ZipInfo,ZIP_DEFLATED

import numpy as np
from matplotlib.patches import Circle,Rectangle,Polygon

from robot.ledger import ROOT,hash_file
from robot.storage import Budget
from hardware.cad import early_layout as e,early_audit
from scripts.cloth_report import style,save,plt
from scripts.strip_kit import INK,GREEN,MUTED,ORANGE,ICE

OUT=early_audit.OUT
BOOK=ROOT/"hardware/cad/early.md"
KIT=OUT/"early-fit.zip"
TEAL="#62b5aa"
GOLD="#eda844"
SLATE="#c9dce6"


def diagram():
    style()
    fig=plt.figure(figsize=(297/25.4,210/25.4))
    ax=fig.add_axes([0,0,1,1],xlim=(0,297),ylim=(0,210),aspect="equal")
    ax.axis("off")
    def text(x,y,t,size=8.6,c=INK,b=False,align="left"):
        ax.text(x,y,t,va="center",ha=align,weight="bold" if b else "normal",color=c,fontsize=size)
    def line(x,y,h,v,color=MUTED,lw=.65,ls="-"):
        ax.plot([x,h],[y,v],c=color,lw=lw,ls=ls)
    def box(x,y,w,h,c,edge="none"):
        ax.add_patch(Rectangle((x,y),w,h,fc=c,ec=edge,lw=.7))
    def panel(x,y,label,t):
        box(x,y-2.6,7.,5.2,GREEN)
        text(x+3.5,y,label,8,"white",True,"center")
        text(x+10,y,t,10,INK,True)
    def pad(x,y,r,c,edge=INK):
        ax.add_patch(Circle((x,y),r,fc=c,ec=edge,lw=.7))
    box(0,205,297,5,GREEN)
    text(11,196,"Early cartridge    /    2.70 mm stop",18,INK,True)
    text(286,196,"F41a     •     UNPOWERED FIT     •     mm",9,GREEN,True,"right")
    text(11,187,"Use the revised drum and four long followers together. Keep the mechanism unloaded. The shaded spring spaces are empty in the fit test.",9,MUTED)
    line(11,181,286,181)
    panel(11,173,"A","Neutral   /   Y–Z projection through the pockets")
    panel(149,173,"B","Nominal geometry   /   dimensions in mm")
    x,y,s=70.,105.,2.30
    r=s*e.follower.SHELL
    pad(x,y,r,ICE)
    pad(x,y,10.4*s,"white")
    pad(x,y,5.1*s,"white",MUTED)
    for i in (-1,1):
        box(x+s*i*(14.3 if i>0 else 18.8),y-s*e.WINDOW,4.5*s,2.*s*e.WINDOW,"white",INK)
        pad(x+i*s*e.RSTOP,y,e.PIN*s,GOLD)
    for c in e.tracks():
        side=1 if not c["track"] else -1
        z=y+s*c["offset"]
        head=c["head"]
        end=c["end"]
        half=e.CHANNEL*.5
        step=c["inner"]
        outer=c["outer"]
        outline=[(-end,-half),(-head,-half),(-head,-step),(head,-step),(head,-half),(end,-half),
                 (end,half),(head,half),(head,outer),(-head,outer),(-head,half),(-end,half)]
        pts=np.array(outline)*[s,side*s]+[x,z]
        ax.add_patch(Polygon(pts,fc="white",ec=INK,lw=.7))
        for h in (1,-1):
            a=e.pose(c,0,h)
            box(x+s*min(h*a["face"],h*a["back"]),z-s*2.4,s*1.5,s*4.8,TEAL,INK)
            start=x+s*min(h*a["end"],h*a["start"])
            box(start,z-s*2.3,s*c["free"],s*4.6,"#fff0d3")
            line(start,z,start+s*c["free"],z,MUTED,.45,":")
        pad(x,z,e.PIN*s,GOLD)
        text(x,z+9,"PRIMARY" if side>0 else "SECONDARY",7.7,INK,True,"center")
    line(x-63,y,x+63,y,MUTED,.37,"-.")
    line(x,y-61,x,y+61,MUTED,.37,"-.")
    text(x,y+4,"Ø10.2",7.2,MUTED,False,"center")
    text(x,y+62.3,"Ø50.74",8.3,INK,True,"center")
    text(x+62,y+3,"+Y",8,INK,True)
    text(x-3,y+56,"+Z",8,INK,True,"right")
    for k,(color,label) in enumerate(((GOLD,"3 mm pin"),(TEAL,"Follower"),("#fff0d3","Empty length"))):
        t=14+k*40
        box(t,32,5,4,color,MUTED)
        text(t+7,34,label)
    table=[("Track","B  •  primary","D  •  secondary"),
           ("Pin radius from axis","14.55","17.90"),
           ("Half throat along Y","1.54365","3.63396"),
           ("End of pocket from center","15.56615","13.15646"),
           ("Inboard lip from track axis","1.80","2.15"),
           ("Spring free length reference","12.50","8.00"),
           ("Space left at stop above solid","","")]
    space=e.clearances()["tracks"]
    table[-1]=(table[-1][0],*(f'{q["coil_at_stop"]:.3f}' for q in space))
    for i,row in enumerate(table):
        h=164.-7.5*i
        if i%2==0:
            box(149,h-3.75,137,7.5,INK if not i else ICE)
        for j,item in enumerate(row):
            text((152,232,270)[j],h,item,8.75,"white" if not i else INK,not i,"center" if j else "left")
    text(149,110,"Slot 4.90 wide   •   outboard lip 1.70 from track axis   •   free play 0.0225",8.2,MUTED)
    panel(149,98,"C","Section through a follower   /   X right")
    # Exaggerate axial gaps in this schematic only.
    box(151,61,11,27,SLATE,INK)
    box(165,61,55,6,ICE,INK)
    box(165,82,55,6,ICE,INK)
    box(214,61,10,27,ICE,INK)
    box(165,68.8,46,11.4,TEAL,INK)
    text(188,74.5,"5.18",9,INK,True,"center")
    text(156,56.5,"Lid",8,MUTED,False,"center")
    text(219,56.5,"Floor",8,MUTED,False,"center")
    line(162,50.,214,50.)
    for xx in (162,214):
        line(xx,48.,xx,52.)
    text(188,45.4,"5.30 available",8.6,INK,True,"center")
    for i,label in enumerate(("Follower    ×4","1.50 along slot","4.80 across","5.18 axial","","Stop angle ±0.270 rad",f"Stop window ±{e.WINDOW:.4f}",
                              "Axial gaps exaggerated")):
        text(233,87.-6.5*i,label,8.6,INK if i<7 else MUTED,i==0)
    text(149,30,"Use labeled dimensions. Verify the fit strip before trying these parts.",8.4,MUTED)
    line(11,23.,286,23.)
    text(11,16,"Cold fit only    /    no springs, load or motor power",10.5,ORANGE,True)
    text(286,16,"Never combine the earlier 0.300 rad drum with these dimensions.",8.5,ORANGE,True,"right")
    text(11,7,"Pin drive with 10 mm pitch radius   •   zero slide and carrier displacement   •   illustration excludes the gear profile",8,MUTED)
    text(286,7,"HUMANOID     •     HAND DEVELOPMENT",8,INK,True,"right")
    return fig


def sheet():
    out=io.StringIO()
    w=csv.writer(out,lineterminator="\n")
    w.writerow(["track","side","copy","width_mm","depth_mm","lip_mm","head_mm","pocket_end_mm","shoe_along_mm",
                "shoe_across_mm","shoe_axial_mm","free_slide","controls","instrument","bound_mm","notes"])
    for slot in ("B","D"):
        for sign in ("pos","neg"):
            w.writerow([slot,sign]+[""]*14)
    return out.getvalue().encode()


def files():
    d=early_audit.check(local=True)
    items={"measurements.csv":sheet(),"early.json":early_audit.SOURCE.read_bytes(),
           "guide.md":BOOK.read_bytes(),"early.pdf":(OUT/"early.pdf").read_bytes()}
    for name,obj in d["files"].items():
        for entry in [obj] if name=="reference" else (obj["step"],obj["stl"]):
            path=ROOT/entry["path"]
            items[path.name]=path.read_bytes()
    items["SHA256SUMS"]="".join(f"{hashlib.sha256(v).hexdigest()}  {n}\n" for n,v in sorted(items.items())).encode()
    return items


def verify():
    items=files()
    with ZipFile(KIT) as archive:
        assert archive.testzip() is None and archive.namelist()==sorted(items)
        for k,v in items.items():
            assert archive.read(k)==v
        assert archive.read("early.pdf").startswith(b"%PDF-")
    return hash_file(KIT)


if __name__=="__main__":
    with Budget().reserve(24_000_000):
        fig=diagram()
        fig.savefig(OUT/"early.pdf",metadata=dict(CreationDate=None,ModDate=None))
        save(fig,"early_fit")
        data=files()
        temp=KIT.with_suffix(".tmp")
        with ZipFile(temp,"w") as zp:
            for name in sorted(data):
                zp.writestr(ZipInfo(name),data[name],compress_type=ZIP_DEFLATED)
        temp.replace(KIT)
        print(KIT.relative_to(ROOT),KIT.stat().st_size,verify())
