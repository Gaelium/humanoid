"""F41b–c. Package and readout error budget. Works without the solid kernel."""
from math import pi
import numpy as np
from matplotlib.patches import Rectangle,Circle,Polygon,Wedge

from hardware.cad import optical_audit
from robot.storage import Budget
from scripts import opposed_model as op,optical_cost
from scripts.cloth_report import E,save,style,plt,COLORS,write_table
from scripts.strip_kit import INK,GREEN,MUTED,ORANGE,ICE


def results():
    return list(op.rows()),list(op.sweep()),list(op.alias())


def layout(d,output=True):
    fig,(a,b)=plt.subplots(1,2,figsize=(12.4,6.),gridspec_kw=dict(width_ratios=(1.,1.2)))
    fig.subplots_adjust(left=.045,right=.977,top=.802,bottom=.164,wspace=.16)
    fig.text(.027,.931,"Reading the twist across a spring cartridge",fontsize=16.5,weight="bold",color=INK)
    fig.text(.027,.87,"Two opposed groups on each face   /   10 repeats around a 21.3 mm radius   /   0.5 mm nominal gap   /   millimeters",fontsize=10.,color=MUTED)
    for ax in (a,b):
        ax.set_aspect("equal")
        ax.grid(False)
        ax.axis("off")
    a.set(xlim=(-33.,33.),ylim=(-31.,31.))
    for r,col in ((25.37,"#dce9eb"),(18.7,"#f6f7f3"),(6.,"#8098a6"),(3.,"#385268")):
        a.add_patch(Circle((0,0),r,facecolor=col,ec=MUTED,lw=.7))
    for i in range(360):
        v=.5+.37*np.cos((i+.5)*pi/18.)
        a.add_patch(Wedge((0,0),22.8,i,i+1.05,width=3.,facecolor=(v,v,v),lw=0.))
    for i,p in enumerate([17,14.55,-17,-17.9]):
        a.add_patch(Circle((p,0.) if i%2==0 else (0.,p),1.5,fc="#d6a266",ec=INK,lw=.65))
    for j,(side,c) in enumerate((("input",ORANGE),("output",GREEN))):
        for group in range(2):
            box=np.array(d["dimensions"][f"{side}_pcb_{group}"]["bounds_mm"])[:,1:]-[11.1,0.]
            a.add_patch(Rectangle(box[0],*(box[1]-box[0]),fc=c,alpha=.22,ec=c,lw=.85))
            for t in op.angles(j==0)[group]:
                base=np.array([[20.3,-1.25],[20.3,1.25],[22.3,1.25],[22.3,-1.25]])
                mat=np.array([[np.cos(t),np.sin(t)],[-np.sin(t),np.cos(t)]])
                a.add_patch(Polygon(base@mat,fc=c,ec="white",lw=.65))
    a.text(0,8.7,"Blocked axle",ha="center",fontsize=8.5,color=INK)
    a.text(0,-10.,"Same axis",ha="center",fontsize=8,color=MUTED)
    a.text(0,27.9,"Rear input",ha="center",fontsize=9,color=ORANGE,weight="bold")
    a.text(26.7,10.3,"Front",ha="center",fontsize=9,color=GREEN,weight="bold")
    a.text(26.7,7.5,"output",ha="center",fontsize=9,color=GREEN,weight="bold")
    a.text(0,-30.,"Both faces projected onto Y–Z",ha="center",fontsize=9.2,color=INK)
    # Unwrap both ends of the cartridge at the reader radius.
    b.set(xlim=(83.,100.6),ylim=(-6.4,6.4))
    def slab(x,y,w,h,col):
        b.add_patch(Rectangle((x,y),w,h,fc=col,ec=INK,lw=.6))
    slab(87.2,-3.8,1.5,7.6,"#e2b58a")
    slab(88.9,-3.8,6.65,7.6,"#9acfc4")
    for xs in ((84.7,85.7,87.1,ORANGE),(97.05,96.15,95.55,GREEN)):
        board,base,track,color=xs
        slab(board,-3.,1.,6.,"#829eaa")
        slab(base,-1.25,.9,2.5,color)
        slab(track,-3.8,.10,7.6,INK)
    b.text(87.95,4.25,"Input",color=ORANGE,ha="center",weight="bold",size=9.4)
    b.text(92.23,4.25,"Output",color=GREEN,ha="center",weight="bold",size=9.4)
    b.text(92.23,.08,"Spring drum",ha="center",fontsize=10,color=INK)
    b.text(92.23,-.58,"6.65",ha="center",size=9.2,color=INK)
    for x in (85.2,97.55):
        b.text(x,3.4,"Board",size=8.1,ha="center",color=INK)
    for x,xt in ((86.85,85.05),(95.90,97.85)):
        b.annotate("0.50 air",xy=(x,0.),xytext=(xt,-4.55),ha="center",color=MUTED,
                   arrowprops=dict(arrowstyle="-",lw=.8,color=MUTED,connectionstyle="angle,angleA=0,angleB=90,rad=2"),size=8.6)
    b.text(91.67,5.65,"Reader at R21.3   /   axial dimensions",ha="center",size=9.2,color=INK)
    b.text(91.67,-5.95,"X increases toward the pad   →",ha="center",size=9.2,color=INK)
    fig.text(.027,.055,"Air gaps shown on a solid section of the rim. Input and output readers occupy different azimuths. Thin dark bands are 0.10 mm films.",color=MUTED,fontsize=9.3)
    if output:
        save(fig,"opposed")
    return fig


def plot(sweeps):
    fig,(a,b)=plt.subplots(1,2,figsize=(12.3,5.5))
    fig.subplots_adjust(left=.075,right=.973,top=.777,bottom=.222,wspace=.235)
    fig.text(.028,.928,"Opposed readers cancel most of the modeled offset",fontsize=16.2,weight="bold")
    fig.text(.028,.867,"Shaft-equivalent twist   /   two 12-bit readouts   /   assumed optical response   /   no measured sensor performance",fontsize=9.4,color=MUTED)
    for g,label in ((1,"Single group"),(2,"Opposed")):
        v=[max(x["peak_um"] for x in sweeps if x["runout_um"]==u and x["triplets"]==g) for u in op.RUNOUT]
        a.plot(op.RUNOUT,v,marker="o",ms=5.,label=label,color=COLORS[2-g],lw=2.)
    a.set(xlabel="Center offset on each face (µm)",ylabel="Largest sampled twist error (µm)",ylim=(-3.,81.))
    a.legend(loc="upper left",frameon=False,fontsize=9)
    xs=np.linspace(0.,1.25,151)
    for i,(key,name) in enumerate((("at_rest","Rest"),("fast","70 µs age"),("slow","200 µs age"))):
        b.plot(xs,[op.allowance(50.,True,float(u*.01),key)["total_um"] for u in xs],lw=2.,label=name,c=COLORS[i])
    b.set(xlabel="Bound per reading (% of AC signal)",ylabel="Worst-case bound (µm)",ylim=(0.,55.),xlim=(0.,1.25))
    b.legend(loc="upper left",frameon=False,fontsize=8.8)
    b.scatter([.5],[op.allowance(50.,True,.005,"fast")["total_um"]],c=COLORS[1],s=31.,zorder=10)
    for ax in (a,b):
        ax.axhline(25.,lw=1.,color=INK,ls="--")
    a.text(98.,27.,"25 µm limit",ha="right",color=MUTED,size=8.7)
    fig.text(.028,.05,"Left   /   Opposite offsets and ADC rounding only.      Right   /   Opposed readers with 50 µm offsets, finite timing, rounding and bounded channel errors.",size=8.9,color=MUTED)
    save(fig,"opposed_error")


TABLES=("optical_budget","optical_sweep","optical_wrap")

if __name__=="__main__":
    with Budget().reserve(15_000_000):
        d=optical_audit.check(local=True)
        tables=results()
        for k,values in zip(TABLES,tables,strict=True):
            write_table(E/(k+".csv"),values)
        style()
        layout(d)
        plot(tables[1])
        print(optical_cost.tables())
