"""Fit sheet, original passive bracket mesh and two F39w cover options."""
import csv
import hashlib
import io
from zipfile import ZipFile,ZipInfo,ZIP_DEFLATED
import numpy as np
from matplotlib.patches import Polygon,Rectangle,Circle
from hardware.cad import pad_check,audit
from robot.ledger import ROOT,hash_file
from robot.storage import Budget
from scripts.cloth_report import style,save,plt
from scripts.strip_kit import INK,GREEN,MUTED,ORANGE,ICE

OUT=ROOT/".local/fit/end64"
GUIDE=ROOT/"hardware/cad/end64.md"
KIT=OUT/"end64-fit.zip"
YELLOW="#edb048"
MINT="#b6ded7"


def diagram():
    data=pad_check.check()["concepts"]
    style()
    fig=plt.figure(figsize=(297/25.4,210/25.4))
    ax=fig.add_axes([0.,0.,1.,1.],aspect="equal",xlim=(0,297),ylim=(0,210))
    ax.axis("off")
    def text(x,y,t,size=8.6,c=INK,b=False,align="left",angle=0):
        ax.text(x,y,t,va="center",ha=align,weight="bold" if b else "normal",color=c,fontsize=size,rotation=angle)
    def line(x,y,u,v,c=MUTED,lw=.7,ls="-"):
        ax.plot([x,u],[y,v],color=c,lw=lw,ls=ls)
    def dim(x,y,u,v,t):
        ax.annotate("",(x,y),(u,v),arrowprops=dict(arrowstyle="<->",color=MUTED,
                    shrinkA=0,shrinkB=0,lw=.75,mutation_scale=8))
        ax.text((x+u)/2,(y+v)/2,t,ha="center",va="center",fontsize=8.6,weight="bold",
                color=INK,rotation=90 if u==x else 0,bbox=dict(facecolor="white",edgecolor="none",pad=1.4))
    def panel(x,y,k,s):
        ax.add_patch(Rectangle((x,y-2.6),7,5.2,color=GREEN))
        text(x+3.5,y,k,8,"white",True,"center")
        text(x+10,y,s,10,INK,True)
    ax.add_patch(Rectangle((0,205),297,5,color=GREEN))
    text(11,196,"Shared fingertip    /    64 mm end",18,INK,True)
    text(286,196,"F39w     •     UNPOWERED FIT     •     mm",9,GREEN,True,"right")
    text(11,187,"One finger shown at zero gap. Rotate the other 180° about X. View A shows the solid end with its skin hidden on the flats. Use labeled dimensions.",9,MUTED)
    line(11,182,286,182)
    panel(11,175,"A","Face view    /    X right, Z up")
    x,y,s=27.,103.,1.08
    def front(a,b):
        return x+s*a,y+s*b
    outline=[(0,-52),(44,-52),(44,-32),(58,-32),(58,32),(44,32),(44,52),(0,52)]
    ax.add_patch(Polygon([front(*p) for p in outline],closed=True,fc=MINT,ec=INK,lw=1.))
    ax.add_patch(Rectangle(front(50,-32),s*8,64*s,fc=YELLOW,ec=INK,lw=.75))
    ax.add_patch(Rectangle(front(0,-19.2),8.2*s,38.4*s,ec=GREEN,fc="none",lw=1.,ls="--"))
    for z in (-11.,11.):
        ax.add_patch(Circle(front(4,z),3.1*s,fc="white",ec=INK,lw=.75))
        ax.add_patch(Circle(front(4,z),1.65*s,fc=ICE,ec=INK,lw=.65))
    line(*front(-3,0),*front(61,0),ls=":")
    line(*front(0,11),*front(58,11),ORANGE,ls="--")
    text(*front(25,34),"Heel",10,GREEN,True,"center")
    text(*front(25,27),"44 × 104",9,INK,False,"center")
    text(*front(25,-28),"2 holes Ø3.3",9,INK,True,"center")
    text(*front(25,-34),"Ø6.2 seats",9,INK,False,"center")
    text(*front(25,-41),"22 apart",9,INK,False,"center")
    dim(*front(-8,-52),*front(-8,52),"104")
    dim(*front(65,-32),*front(65,32),"64")
    dim(*front(44,42),*front(58,42),"14")
    dim(*front(0,-58),*front(58,-58),"58")
    text(11,32,"Hole centers at X = 130, Z = ±11",8.7,INK,True)
    text(11,25,"Rear recess ends at X = 134.2 and Z = ±19.2.",8.5,MUTED)
    text(11,18,"Dashed orange line shows section plane.",8.5,ORANGE)
    for i,k in enumerate(("solid","wrap")):
        m=data[k]["target"]
        yy=175-i*79
        panel(112,yy,("B","C")[i],("Solid R8 end    /    2 mm gripping face","R7 core    /    1 mm wrap")[i])
        x1,y1,a=124.,yy-51.,2.40
        def uv(q):
            return np.array([x1,y1])+a*np.array(q)
        def shape(r,flat=False):
            arc=[(50.,2.),(50.,16.)] if flat else [(50.+r*np.cos(t),8.+r*np.sin(t)) for t in np.linspace(-np.pi/2,np.pi/2,81)]
            return [(0,2. if flat else 8.-r),*arc,(0,16. if flat else 8.+r)]
        def poly(points,c,ec=INK):
            ax.add_patch(Polygon([uv(p) for p in points],closed=True,fc=c,ec=ec,lw=.73))
        poly(shape(8),YELLOW)
        poly(shape(7.,not i),MINT)
        poly([(0,4.8),(8.2,4.8),(8.2,16),(0,16)],"white")
        u=2. if not i else 1.
        poly([(.9,u),(7.1,u),(5.65,u+1.45),(5.65,4.8),(2.35,4.8),(2.35,u+1.45)],"white")
        line(*uv((4.,u)),*uv((4.,17.)),ls=":")
        dim(*uv((-3.,0.)),*uv((-3.,16.)),"16")
        text(*uv((28,10.)),"Core",9.5,GREEN,True,"center")
        text(*uv((28,7.3)),f'{m["polymer_g"]:.2f} g    /    {100*m["fraction"]:.1f}% solid',9,INK,False,"center")
        text(*uv((51. if i else 54.,8.)),"R7" if i else "R8",8.7,INK,True,"center")
        text(112,yy-57,"X = 126",8,MUTED)
        text(193,yy-57,"Y = 0    /    gripping surface",8,ORANGE,True,"center")
        text(264,yy-57,"X = 184",8,MUTED)
        text(112,yy-66,f'Section at Z = 11     /     Cover {m["silicone_g"]:.2f} g     /     Total 65 g with two assumed 2 g fasteners',8.8,INK)
    line(11,11,286,11)
    text(11,6,"Fit check only    /    Cover removed for mounting    /    Densities and fastener masses are assumptions",8.2,MUTED)
    text(286,6,"HUMANOID     •     HAND DEVELOPMENT",8,INK,True,"right")
    return fig


def form():
    buffer=io.StringIO()
    w=csv.writer(buffer,lineterminator="\n")
    w.writerow(["style","copy","core_g","skin_g","fasteners_g","length_mm","heel_mm","nose_mm","thickness_mm",
                "seat_wall_mm","hole_spacing_mm","recess_width_mm","fits_stem","driver_access","balance_x_mm","notes"])
    for name in pad_check.METHODS:
        for copy in range(1,4):
            w.writerow([name,copy]+[""]*14)
    return buffer.getvalue().encode()


def files():
    d=pad_check.check(local=True)
    stem=audit.check()["stl"]["0_stem"]
    path=ROOT/stem["file"]
    assert hash_file(path)==stem["sha256"]
    items={path.name:path.read_bytes(),"measurements.csv":form(),"guide.md":GUIDE.read_bytes(),
           "pad64.json":pad_check.SOURCE.read_bytes(),"end64.pdf":(OUT/"end64.pdf").read_bytes()}
    for variant in d["concepts"].values():
        for info in variant["files"].values():
            for ext in ("step","stl"):
                p=ROOT/info[ext]["path"]
                items[p.name]=p.read_bytes()
    items["SHA256SUMS"]="".join(f"{hashlib.sha256(v).hexdigest()}  {p}\n" for p,v in sorted(items.items())).encode()
    return items


def verify():
    items=files()
    with ZipFile(KIT) as archive:
        assert archive.testzip() is None and archive.namelist()==sorted(items)
        for k,v in items.items():
            assert archive.read(k)==v
        assert archive.read("end64.pdf").startswith(b"%PDF-")
    return hash_file(KIT)


def package():
    with Budget().reserve(16_000_000):
        fig=diagram()
        fig.savefig(OUT/"end64.pdf",metadata=dict(CreationDate=None,ModDate=None))
        save(fig,"end64")
        items=files()
        temp=KIT.with_suffix(".tmp")
        with ZipFile(temp,"w") as zp:
            for name in sorted(items):
                zp.writestr(ZipInfo(name),items[name],compress_type=ZIP_DEFLATED)
        temp.replace(KIT)
        print(KIT.relative_to(ROOT),KIT.stat().st_size,verify())


if __name__=="__main__":
    package()
