"""F45b. Rear pocket and seat comparison for a dry, unpowered inspection."""
import csv
import hashlib
import io
from zipfile import ZipFile,ZipInfo,ZIP_DEFLATED

from matplotlib.patches import Circle,Polygon,Rectangle

from hardware.cad import seated_check as check
from hardware.fea import seat_balance as eq
from robot.ledger import ROOT,hash_file
from robot.storage import Budget
from scripts.backed_kit import INK,GREEN,MUTED,ORANGE,ICE
from scripts.cloth_report import plt,style,save

OUT=check.OUT
KIT=OUT/"seat-kit.zip"
BOOK=ROOT/"hardware/seat.md"
MINT="#99d8ca"


def diagram():
    style()
    f=plt.figure(figsize=(297/25.4,210/25.4))
    a=f.add_axes([0,0,1,1])
    a.axis("off")
    a.set(xlim=(0,297),ylim=(0,210),aspect="equal")
    def text(x,y,s,size=9,color=INK,b=False,ha="left",**kw):
        a.text(x,y,s,va="center",ha=ha,fontsize=size,color=color,weight="bold" if b else "normal",**kw)
    def line(x,y,u,v,c=MUTED,lw=.65,ls="-"):
        a.plot((x,u),(y,v),color=c,lw=lw,ls=ls)
    def box(x,y,w,h,fc,ec="none",lw=.8):
        a.add_patch(Rectangle((x,y),w,h,facecolor=fc,edgecolor=ec,lw=lw))
    box(0,178,297,32,INK)
    text(11,199,"Compare two seated jaw ends",17,"white",True)
    text(11,187,"Fit study   /   X forward   /   Z across the heel   /   dimensions in mm",10,"white")
    text(286,198,"F45b   /   01",11,"white",True,"right")
    text(286,187,"UNPOWERED",10,"#b3e4d8",True,"right")
    text(11,169,"01",9,GREEN,True)
    text(22,169,"Map of bearing contact at Y = 5",11,INK,True)
    for x0,k in ((12,"short"),(86,"long")):
        h=eq.LENGTHS[k]-126.
        text(x0+29,157,f"{h:.0f} mm support",10,INK,True,"center")
        outline=[(0,-52),(44,-52),(44,-32),(58,-32),(58,32),(44,32),(44,52),(0,52)]
        a.add_patch(Polygon([(x0+x,98+z) for x,z in outline],fc=ICE,ec=INK,lw=.8))
        z=eq.MIN_Z+18.
        for bottom,top in ((eq.MIN_Z,-3.-z),(-3.+z,19.)):
            box(x0,98+bottom,h,top-bottom,MINT,GREEN)
        for x in eq.LOCS[k]:
            for u in (-11.,11.):
                a.add_patch(Circle((x0+x-126.,98+u),1.65,facecolor="white",ec=INK,lw=.75))
        line(x0+29,46,x0+29,150,MUTED,.5,":")
        line(x0,98,x0+58,98,MUTED,.5,":")
        text(x0+29,141,"155",8.4,MUTED,True,"center")
        text(x0-1,40,"126",8,MUTED,False,"center")
        text(x0+h,40,f"{126+h:.0f}",8,GREEN,True,"center")
        text(x0+58,40,"184",8,MUTED,False,"center")
    text(156,169,"02",9,GREEN,True)
    text(167,169,"Inspect before fitting the skin",11,INK,True)
    for j,t in enumerate(("Match the core and stem by support length.",
                          "The 38 mm support cannot fit the short pocket.",
                          "The green area carries compression in the model.",
                          "The white circles show the core clearance holes.",
                          "Check open grooves and access with the core off.")):
        text(156,157-j*7.5,t)
    for j,(label,value) in enumerate((("Seat and slot width","38.0  /  38.4"),("End relief","0.20"),
                                      ("Pilot X positions","130   or   130, 158"),("Pilot Z positions","−11, +11"),
                                      ("Stem bore and core clearance","Ø2.50  /  Ø3.30"))):
        y=111.-j*8.2
        if j%2==0:
            box(156,y-4.,130,8.,ICE)
        text(158,y,label,8.7)
        text(284,y,value,8.7,GREEN,True,"right")
    text(156,64,"03",9,GREEN,True)
    text(167,64,"Preserve the inside grip datum",11,INK,True)
    text(156,54,"Check for a gap or rocking with the end supported.")
    text(156,46,"Compare the 155 mm mark to the unloaded position.")
    text(156,38,"The 36 N model input is never a proof load.",9,ORANGE,True)
    line(11,29,286,29)
    text(11,22,"Projected plan view only. No threads, seal, assembly torque or working load specified.",9,INK,True)
    text(11,14,"A4 landscape   /   print at 100%   /   check the scale against a ruler",8.5,MUTED)
    line(231,16,281,16,INK,1)
    for x in (231,256,281):
        line(x,13,x,19,INK,1)
    text(256,23,"50 mm",9,INK,True,"center")
    return f


def readings():
    data=io.StringIO()
    w=csv.writer(data,lineterminator="\n")
    w.writerow(("specimen","support","repeat","seat_width_mm","pocket_width_mm","end_relief_mm",
                "seat_gap_mm","datum_y_mm","play_at_X155_mm","uncertainty_mm","access_ok","notes"))
    for key in ("previous","short","long"):
        for i in range(1,4):
            w.writerow(("",key,i,"","","","","","","","",""))
    return data.getvalue().encode()


def files():
    d=check.check(local=True)
    items=[]
    for p in d["designs"].values():
        items.append(p["files"]["assembly"])
        for k in check.PARTS:
            items.extend(p["files"][k][form] for form in ("step","stl"))
    data={(ROOT/item["path"]).name:(ROOT/item["path"]).read_bytes() for item in items}
    assert len(data)==14
    data.update({"README.md":BOOK.read_bytes(),"inspection.pdf":(OUT/"inspection.pdf").read_bytes(),
                 "blank.csv":readings(),"fit.json":(OUT/"fit.json").read_bytes()})
    data["SHA256SUMS"]="".join(f"{hashlib.sha256(data[k]).hexdigest()}  {k}\n" for k in sorted(data)).encode()
    return data


def verify():
    items=files()
    with ZipFile(KIT) as z:
        assert z.testzip() is None and z.namelist()==sorted(items)
        assert z.read("inspection.pdf").startswith(b"%PDF-")
        assert all(z.read(k)==v for k,v in items.items())
    return hash_file(KIT)


def package():
    with Budget().reserve(120_000_000):
        check.check(local=True)
        f=diagram()
        f.savefig(OUT/"inspection.pdf",metadata=dict(CreationDate=None,ModDate=None))
        save(f,"seat_inspection")
        data=files()
        temp=KIT.with_suffix(".tmp")
        with ZipFile(temp,"w") as zp:
            for name in sorted(data):
                zp.writestr(ZipInfo(name),data[name],compress_type=ZIP_DEFLATED)
        temp.replace(KIT)
        print(KIT.relative_to(ROOT),KIT.stat().st_size,verify())


if __name__=="__main__":
    package()
