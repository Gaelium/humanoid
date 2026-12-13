"""F40k. Local passive fit sheet, gauge log and assembly inspection archive."""
import csv
import hashlib
import io
import json
from zipfile import ZipFile,ZipInfo,ZIP_DEFLATED

from matplotlib.patches import Circle,Polygon,Rectangle

from hardware.cad import backed_check,relief_check
from robot.ledger import ROOT,hash_file
from robot.storage import Budget
from scripts.cloth_report import style,plt,save

OUT=backed_check.OUT
KIT=OUT/"tab-kit.zip"
BOOK=ROOT/"hardware/fea/README.md"
INK="#183343"
GREEN="#0b786f"
MUTED="#4a6578"
ORANGE="#b14b17"
ICE="#eaf1f4"


def diagram():
    style()
    fig=plt.figure(figsize=(297/25.4,210/25.4))
    ax=fig.add_axes([0,0,1,1])
    ax.axis("off")
    ax.set(xlim=(0,297),ylim=(0,210),aspect="equal")
    def tx(x,y,t,z=9,c=INK,b=False,ha="left",**kw):
        ax.text(x,y,t,ha=ha,va="center",fontsize=z,color=c,
                fontweight="bold" if b else "normal",**kw)
    def box(x,y,w,h,fc,ec="none",lw=.8):
        ax.add_patch(Rectangle((x,y),w,h,facecolor=fc,edgecolor=ec,lw=lw))
    def line(x,y,u,v,c=MUTED,lw=.65,ls="-"):
        ax.plot([x,u],[y,v],color=c,lw=lw,ls=ls)
    def panel(x,y,h,t):
        tx(x,y,h,9,GREEN,True)
        tx(x+11,y,t,11,INK,True)
    box(0,179,297,31,INK)
    tx(11,199,"Reinforced tab    /    check the fit",17,"white",True)
    tx(11,187,"155 mm wrist     •     64 mm nose     •     millimeters     •     passive mockup only",10,"white")
    tx(286,198,"F40k    /    01",11,"white",True,"right")
    tx(286,187,"UNPOWERED",10,"#b3e4d8",True,"right")
    panel(11,170,"01","Check the new stock from the side")
    panel(169,170,"02","Check the four access holes")
    # Nominal X–Z section through Y = 0, magnified six times. Clip to region of interest.
    def X(a):
        return 15.+6.*(a-96.1)
    def Z(z):
        return 113.+6.*(z+26.4)
    def section(points,color,edge):
        ax.add_patch(Polygon([(X(x),Z(z)) for x,z in points],fc=color,ec=edge,lw=.7))
    section([(96.1,-26.4),(108.4,-26.4),(108.4,-23.8),(121.4,-23.8),(121.4,-23.2),
             (107.8,-23.2),(107.8,-25.8),(96.1,-25.8)],"#afbfc9",INK)
    section([(96.1,-24.2),(104.4,-24.2),(107.4,-22.8),(121.4,-22.8),
             (121.4,-19.3),(118.4,-19.3),(118.4,-21.2),(96.1,-21.2)],"#b8ddd8",GREEN)
    section([(103.9,-21.2),(118.4,-21.2),(118.4,-20.85),(103.9,-20.85)],ORANGE,ORANGE)
    section([(110.4,-20.5),(118.4,-20.5),(118.4,-19.3),(110.4,-19.3)],ICE,MUTED)
    tx(16,161.5,"Tab section at Y = 0, cropped     /     6×",8.5,MUTED)
    tx(106,152.4,"Bearing",8,INK,True)
    tx(37,136,"3.00",9,GREEN,True,"center")
    tx(125,139.4,"1.95",9,GREEN,True,"center")
    tx(16,121,"0.60 cover",8,MUTED)
    line(28,119,28,115)
    line(70,154,74,145.3,ORANGE)
    tx(58,155,"+0.35",9,ORANGE,True)
    line(75,113,75,130)
    tx(72,108,"Ramp 104.4 to 107.4",8.2,MUTED,False,"center")
    line(124,116,125,133.45)
    tx(126,114,"0.40 gap",8.5,INK,True)
    # Flange face seen from +X. Y to the right, Z up.
    u,v=217.,156.
    def face(y,z):
        return u+2*y,v+2*z
    box(*face(-14.,-22.8),62.,45.36,"#b8ddd8",GREEN)
    for y in (-10.,6.):
        for z in (-18.,-3.):
            a,b=face(y,z)
            ax.add_patch(Circle((a,b),5.6,fc=ICE,ec=MUTED,lw=.75))
            ax.add_patch(Circle((a,b),3.2,fc="white",ec=INK,lw=.75))
            line(a-7,b,a+7,b,MUTED,.55,":")
            line(a,b-7,a,b+7,MUTED,.55,":")
    for x in (197,229):
        line(x,157,x,163)
    line(197,161,229,161)
    tx(213,161,"16",8,INK,True,"center",backgroundcolor="white")
    for y in (120,150):
        line(252,y,258,y)
    line(256,120,256,150)
    tx(256,135,"15",8,INK,True,"center",backgroundcolor="white")
    tx(265,149,"+X view",8.5,MUTED)
    tx(265,143,"2×",8.5,MUTED)
    tx(265,132,"Ø3.2",9,INK,True)
    tx(265,126,"Ø5.6",9,INK,True)
    tx(226,105,"Web only     /     stem omitted",8.5,MUTED,False,"center")
    line(11,99,286,99)
    panel(11,91,"03","Dry fit before loading")
    tx(11,82,"Check both parts. Turn the second one 180° about X.",9)
    rows=(("Buildup to bearing","0.35","≥ 0.30"),("Buildup to rack","0.50","≥ 0.30"),
          ("Cover to tab","0.40","≥ 0.35"),("Cover 0.20 inward","0.20","≥ 0.15"))
    for j,row in enumerate((("Location","CAD","Gate"),*rows)):
        y=72.-j*8.4
        if j%2==0:
            box(11,y-4,126,8.35,ICE)
        for i,t in enumerate(row):
            tx([14,98,132][i],y,t,8.7,INK if i<2 else GREEN,j==0 or i==2,"left" if not i else "right")
    panel(153,91,"04","Measure flex independently")
    for j,t in enumerate(("Use a retained sample and an inert reference shoe.",
                          "Compare unloaded and lightly loaded positions.",
                          "Observe rack, shoe, guide and seam of the joint.",
                          "Stop at opening, binding or permanent displacement.",
                          "Test X = 155 first. Keep raw readings local.")):
        tx(153,81-j*7.2,t,9)
    tx(153,40,"36 N is a simulation input, never a proof load.",9,ORANGE,True)
    line(11,30,286,30)
    tx(11,22,"Inspect against the STEP model. Supports, screws, seal and strength unqualified.",9,INK,True)
    tx(11,14,"A4 landscape   /   print at 100%   /   verify gauge before measuring",8.5,MUTED)
    line(231,16,281,16,INK,1)
    for x in (231,256,281):
        line(x,13,x,19,INK,1)
    tx(256,23,"50 mm",9,INK,True,"center")
    return fig


def readings():
    data=io.StringIO()
    w=csv.writer(data,lineterminator="\n")
    w.writerow(("sample","slide","half_gap_mm","cover_shift_mm","cover_clearance_mm",
                "block_mm","rack_mm","rail_mm","uncertainty_mm","notes"))
    for slide in (0,1):
        for gap in (0,18,54):
            for shift in (0,.2):
                w.writerow(("",slide,gap,shift,"","","","","",""))
    return data.getvalue().encode()


def files():
    d=backed_check.check(local=True)
    s=json.loads(backed_check.SOURCE.with_name("stiffen.json").read_text())
    a=relief_check.check()
    items=[d["assembly"]]
    for part in (s["cases"]["tab"],a["files"]["shield"]):
        items.extend((part["step"],part["stl"]))
    data={(ROOT/item["path"]).name:(ROOT/item["path"]).read_bytes() for item in items}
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
    with Budget().reserve(70_000_000):
        backed_check.check(local=True)
        fig=diagram()
        fig.savefig(OUT/"inspection.pdf",metadata=dict(CreationDate=None,ModDate=None))
        save(fig,"tab_inspection")
        payload=files()
        temp=KIT.with_suffix(".tmp")
        with ZipFile(temp,"w") as zp:
            for name in sorted(payload):
                zp.writestr(ZipInfo(name),payload[name],compress_type=ZIP_DEFLATED)
        temp.replace(KIT)
        print(KIT.relative_to(ROOT),KIT.stat().st_size,verify())


if __name__=="__main__":
    package()
