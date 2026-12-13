"""Camera placement and marginal cost relative to the outboard structure."""
import numpy as np

from robot.home_view import calibration
from robot.storage import Budget
from scripts import optical_cost
from scripts.bom import D,usd
from scripts.cloth_report import style,plt,save


def prices():
    unit=D("89")/D("5.6")
    base=optical_cost.replace()["total"].quantize(D(".01"))+D("29.91")
    assert base==D("2766.01")
    tax=D("1.08")
    mount=(unit*D(".132")+D(".08")*20+7)*tax
    center=(unit*D(".628")+5)*tax
    wireless=sum(map(D,("35","19.95","32.95","8","12","12")))*tax+12
    return base,mount,center,wireless


def text():
    b,m,c,w=prices()
    return (f"| Right or left post | {usd(m)} | {usd(b+m)} | 232 g |\n"
            f"| Center instead | {usd(m+c)} | {usd(b+m+c)} | 497 g |\n"
            f"| Right post and conditional bridge | {usd(m+w)} | {usd(b+m+w)} | Bridge mass and draw open |")


def panel():
    style()
    fig,(a,b)=plt.subplots(1,2,figsize=(11.7,5.5),gridspec_kw=dict(width_ratios=(1.17,1)))
    fig.subplots_adjust(left=.075,right=.97,bottom=.165,top=.72,wspace=.24)
    fig.text(.04,.91,"One depth camera on the right post",size=17,weight="bold")
    fig.text(.04,.84,"Chassis frame, mm   /   Solid envelopes   /   Looking toward the work surface",size=10.5)
    from matplotlib.patches import Rectangle,Polygon
    from scipy.spatial import ConvexHull
    import itertools
    cam=calibration("right")
    eye=np.array(cam.eye)*1000
    vertices=eye+np.asarray(list(itertools.product((-54,54),(-17,17),(-42,-8))))@cam.axes
    for ax,(u,v),title in ((a,(1,2),"Facing the hands from behind"),(b,(0,2),"Side view, forward to the right")):
        for (x,y,z),(dx,dy,dz),color in [
            ((-65.,-235.,732.5),(27.,26.,632.5),"#376582"),
            ((-65.,235.,732.5),(27.,26.,632.5),"#376582"),
            ((-65.,-235.,1431.),(13.,13.,66.),"#5e978d"),
            ((-46.,-235.,1494.),(22.,14.,13.),"#c07a3a")]:
            pt=(x,y,z)[u]
            width=(dx,dy,dz)[u]
            ax.add_patch(Rectangle((pt-width,z-dz),2*width,2*dz,color=color))
        proj=vertices[:,[u,v]]
        ax.add_patch(Polygon(proj[ConvexHull(proj).vertices],color="#162d47",alpha=.86))
        ax.plot(*eye[[u,v]],"o",c="#cf4d27",ms=6)
        ax.set_title(title,loc="left",pad=10)
        ax.set_aspect("equal",anchor="N")
        ax.grid(alpha=.15)
        ax.set_xlabel("Lateral y" if u else "Forward x")
        ax.set_ylabel("Height")
    a.set(xlim=(-355,355),ylim=(1180,1575))
    a.annotate("Optical center\ny = −235, z = 1,475",xy=(-235,1475),xytext=(-90,1480),
               arrowprops=dict(arrowstyle="->",color="#293a4b"),fontsize=10)
    a.text(-95,1280,"470 between posts",fontsize=10)
    a.annotate("",xy=(-235,1260),xytext=(235,1260),arrowprops=dict(arrowstyle="<->"))
    b.set(xlim=(-130,130),ylim=(1340,1540))
    b.text(-41,1396,"132 extension",fontsize=9)
    b.annotate("",xy=eye[[0,2]]+143*cam.axes[2,[0,2]],xytext=eye[[0,2]],
               arrowprops=dict(arrowstyle="-|>",lw=1.6,color="#cf4d27"))
    b.annotate("x = 2",xy=(2,1475),xytext=(52,1506),
               arrowprops=dict(arrowstyle="->",color="#cf4d27"),fontsize=10)
    fig.text(.04,.034,"Assumed camera body 108 × 34 × 34. Check connector access, field of view, cable slack and post clearance on the actual unit.",fontsize=9.8)
    save(fig,"view_mount")


if __name__=="__main__":
    with Budget().reserve(5_000_000):
        print(text())
        panel()
