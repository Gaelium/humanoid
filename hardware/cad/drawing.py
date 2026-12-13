"""Dimensioned sections and exploded kinematic groups from the F39f solids."""
from pathlib import Path
import argparse
from functools import lru_cache

import cadquery as cq
import numpy as np
import shapely as geo
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import PathPatch,Rectangle,FancyArrowPatch
from matplotlib.path import Path as Trace
from OCP.BRepTools import BRepTools_WireExplorer
from OCP.TopAbs import TopAbs_REVERSED
from robot.storage import Budget,ROOT
from .parts import PALETTE,assembly,AXIS
from .inspect_fit import bounds,SCENES

INK="#143343"
GRAY="#637887"
RED="#B74830"
GREEN="#087B70"
BLUE="#356986"
OUT=ROOT/"evidence"/"figures"
HERE=Path(__file__).parent


def outline(w):
    vertices=[]
    edge=BRepTools_WireExplorer(w.wrapped)
    while edge.More():
        e=cq.Edge(edge.Current())
        if e.geomType()=="LINE":
            vertices.append(cq.Vertex(edge.CurrentVertex()).toTuple())
        else:
            p=e.sample(.0025)[0]
            if e.wrapped.Orientation()==TopAbs_REVERSED:
                p=p[::-1]
            vertices.extend(a.toTuple() for a in p)
        edge.Next()
    return np.asarray(vertices)


def face_outline(face,axes):
    def ring(w):
        return outline(w)[:,axes]
    p=geo.Polygon(ring(face.outerWire()),[ring(w) for w in face.innerWires()])
    if not p.is_valid:
        p=geo.make_valid(p)
    if not np.isclose(p.area,face.Area(),rtol=.004,atol=.03):
        raise ValueError(f"Section area mismatch {p.area} vs {face.Area()}")
    return p


def section(parts,axis,value,skip=()):
    out=[]
    normal=np.eye(3)[axis]
    plane=cq.Face.makePlane(basePnt=tuple(normal*value),dir=tuple(normal))
    axes=[i for i in range(3) if i!=axis]
    for p in parts:
        limits=bounds(p)
        if p.name in skip or not limits[0,axis]<value<limits[1,axis]:
            continue
        faces=p.body.intersect(plane).Faces()
        for f in faces:
            out.append((p,face_outline(f,axes)))
    return out


def patch(ax,p,color,alpha=1.,lw=.52):
    if p.is_empty or p.area<1.e-5:
        return
    if p.geom_type!="Polygon":
        for g in geo.get_parts(p):
            if g.geom_type in ("Polygon","MultiPolygon","GeometryCollection"):
                patch(ax,g,color,alpha,lw)
        return
    p=geo.orient_polygons(p)
    traces=[Trace(np.asarray(r.coords),closed=True) for r in (p.exterior,*p.interiors)]
    ax.add_patch(PathPatch(Trace.make_compound_path(*traces),linewidth=lw,
                           joinstyle="round",facecolor=color,edgecolor=INK,alpha=alpha))


def draw(ax,solids):
    for p,g in solids:
        patch(ax,g,PALETTE[p.color],lw=.48)


def panel(fig,rect,limits):
    ax=fig.add_axes(rect)
    ax.set_aspect("equal")
    ax.set(xlim=limits[:2],ylim=limits[2:])
    ax.axis("off")
    return ax


def dim(ax,a,b,label,offset=0.,vertical=False,c=INK):
    pts=np.array([a,b],float)
    t,n=(1,0) if vertical else (0,1)
    y=pts[0,n]+offset
    for x in pts:
        p=x.copy()
        p[n]=y
        ax.plot(*np.vstack([x,p]).T,c=c,lw=.65)
        x[n]=y
    ax.add_patch(FancyArrowPatch(*pts,arrowstyle="<|-|>",lw=.72,mutation_scale=9,
                                 shrinkA=0,shrinkB=0,color=c))
    xy=pts.mean(axis=0)
    ax.text(*xy,label,fontsize=9,ha="center",va="center",color=c,rotation=90 if vertical else 0,
            bbox=dict(facecolor="white",edgecolor="none",pad=1.0))


def note(ax,text,xy,at,ha="left",color=INK):
    ax.annotate(text,xy,at,ha=ha,va="center",fontsize=9.1,color=color,
                arrowprops=dict(arrowstyle="-",lw=.68,color=color,shrinkA=3,shrinkB=1),
                bbox=dict(facecolor="white",edgecolor="none",pad=1.))


def title(fig,text,sub,index):
    fig.text(.043,.937,text,fontsize=20,color=INK,weight="bold")
    fig.text(.043,.899,sub,fontsize=10.2,color=GRAY)
    fig.text(.956,.947,index,fontsize=11.5,ha="right",color=BLUE,weight="bold")
    fig.add_artist(plt.Line2D([.043,.956],[.871,.871],transform=fig.transFigure,c="#9EB5BB",lw=.8))


def detail(fig,x,y,label):
    fig.text(x,y,label,fontsize=12.,color=GREEN,weight="bold")


def sections():
    fig=plt.figure(figsize=(14.7,10.4))
    title(fig,"The 155 mm jaw in section","Unpowered fit study   /   dimensions in mm   /   sections at independent scales   /   +X points toward the fingers","F39f    1 / 2")
    parts=assembly(*SCENES[0])
    detail(fig,.044,.829,"A     Assembled at 36 mm opening")
    ax=panel(fig,[.026,.126,.45,.68],[25.,212.,-94.,92.])
    draw(ax,section(parts,2,-10.55))
    dim(ax,(49.,74.2),(184.,74.2),"135",10.)
    dim(ax,(108.4,-75.),(108.4,75.),"150",-74.,True)
    dim(ax,(170.,-18.),(170.,18.),"36",23.,True)
    note(ax,"Rail", (112.,49.),(141.,58.))
    note(ax,"Sleeve bore",(130.,21.),(158.,7.))
    note(ax,"Block",(117.,2.),(141.,-8.))
    note(ax,"Rack",(101.,-26.),(127.,-47.))
    note(ax,"Floating cage",(89.,72.),(142.,68.))
    ax.text(113.,-88.,"XY plane    ·    Z = −10.55",ha="center",color=GRAY,fontsize=9.5)
    detail(fig,.49,.829,"B     Two spring channels")
    ax=panel(fig,[.466,.48,.254,.33],[-25.,47.,-32.,32.])
    cold=assembly(0.,-.13)
    cut=section(cold,0,91.4,skip=("yoke",))
    draw(ax,cut)
    dim(ax,(AXIS-25.37,0.),(AXIS+25.37,0.),"Ø50.74",29.)
    ax.text(AXIS,0.,"X = 91.4",ha="center",va="center",fontsize=8.4,color=INK)
    note(ax,"Stop",(28.,-2.),(45.,-7.),"right")
    note(ax,"Pin",(13.,14.4),(43.,19.),"right")
    ax.text(AXIS,-30.,"Closed    ·    twist −0.13 rad",ha="center",fontsize=9.,color=GRAY)
    detail(fig,.733,.829,"C     The opposed racks")
    ax=panel(fig,[.714,.48,.261,.33],[-26.,48.,-31.,31.])
    cut=section(parts,0,99.85,skip=("yoke",))
    draw(ax,cut)
    circle=plt.Circle((AXIS,0.),10.,fill=False,edgecolor=RED,ls="--",lw=.8)
    ax.add_patch(circle)
    note(ax,"20 teeth",(3.6,6.4),(-24.,1.))
    note(ax,"Ø12",(16.,1.),(44.,3.),"right")
    ax.text(AXIS,-29.,"X = 99.85    ·    module 1",ha="center",fontsize=9.,color=GRAY)
    detail(fig,.49,.439,"D     Staggered blocks at X = 116")
    ax=panel(fig,[.485,.229,.475,.182],[-78.,78.,-28.,28.])
    draw(ax,section(parts,0,116.))
    dim(ax,(-36.45,20.5),(4.45,20.5),"40.9",6.)
    dim(ax,(36.45,-20.5),(36.45,-.50),"20",11.,True)
    ax.text(-69.,-17.,"1 mm between blocks",color=GRAY,fontsize=9.)
    fig.text(.493,.178,"X = 108.4 rail bed      /      X = 118.4 block face      /      X = 121.4 flange",fontsize=9.6,color=INK)
    fig.text(.493,.145,"Two 100 mm rails      /      54 mm stroke per jaw      /      2.55 mm end reserve",fontsize=9.6,color=INK)
    fig.add_artist(plt.Line2D([.043,.956],[.101,.101],transform=fig.transFigure,c="#9EB5BB",lw=.8))
    fig.text(.044,.057,"Dark blue marks motor space. Orange and teal show opposing drive components. Yellow marks the compliant face. Fasteners and guards are incomplete.",fontsize=9.7)
    return fig


def project(ax,items,plane,origin,hi=None):
    """Silhouettes of tessellated solids with independently projected section faces."""
    for p in items:
        v,t=p.body.tessellate(.005,.10)
        vs=np.asarray([q.toTuple() for q in v])
        coords=(vs-origin[0])@plane+origin[1]
        a=coords[np.asarray(t,int)]
        area=(a[:,1,0]-a[:,0,0])*(a[:,2,1]-a[:,0,1])-(a[:,1,1]-a[:,0,1])*(a[:,2,0]-a[:,0,0])
        # Keep one side. Duplicates on coplanar seams use a precision grid.
        tr=geo.polygons(a[area>1.e-10])
        g=geo.union_all(tr,grid_size=.001)
        # Close sub-pixel cracks between independently tessellated faces.
        g=g.buffer(.012,join_style=2).buffer(-.012,join_style=2).simplify(.008)
        if g.geom_type=="Polygon":
            g=geo.Polygon(g.exterior,[r for r in g.interiors if geo.Polygon(r).area>.01])
        patch(ax,g,PALETTE[p.color],lw=.65)
        if hi is not None:
            # Use the actual orthogonal section just inside the front as a detail.
            for part,q in section([p],0,hi):
                def transform(points):
                    v=np.column_stack((np.full(len(points),hi),points))
                    return (v-origin[0])@plane+origin[1]
                projected=geo.transform(q,transform)
                patch(ax,projected,{"drum_pinion":"#B0DBD3","drive_plate":"#F4B97C","0_stem":"#58A99D",
                                    "spine":"#AABFCB","0_block":"#8D9CB8"}.get(p.name,"#96B8C1"),lw=.46)


def exploded():
    fig=plt.figure(figsize=(14.7,10.4))
    title(fig,"How the two fingers travel","Exploded groups   /   unpowered fit only   /   views enlarged independently   /   fasteners omitted","F39f    2 / 2")
    parts=assembly(0.,-.13)
    index={p.name:p for p in parts}
    ax=panel(fig,[.044,.58,.915,.232],[-36.,312.,-37.,33.])
    detail(fig,.044,.825,"A     Cartridge along the shaft")
    plane=np.array([[.60,.12],[-.80,.09],[0.,np.sqrt(.9775)]])
    shaft=[("Input plate",0.,88.,["drive_plate"]),
           ("Pins",46.,90.,[f"drive_pin_{k}" for k in range(4)]),
           ("Springs and shoes",101.,91.,[k for k in index if k.startswith(("spring_","shoe_"))]),
           ("Output",162.,92.,["drum_pinion"]),
           ("Bearings and shims",229.,99.,["bearing_1","outer_shim","inner_shim","bearing_0"]),
           ("Axle",285.,100.,["axle"])]
    ax.plot([-29,304],[0.,0.],color="#7999a0",ls="--",lw=.75,zorder=-5)
    for text,x,u,names in shaft:
        for k in names:
            offset={"bearing_0":-8.,"bearing_1":8.}.get(k,0.)
            project(ax,[index[k]],plane,(np.array([u,AXIS,0.]),np.array([x+offset,0.])),
                    {"Output":89.1,"Input plate":87.3}.get(text))
        ax.text(x,-34.,text,fontsize=10.,color=INK,ha="center")
    detail(fig,.044,.519,"B     Carrier and one jaw")
    ax=panel(fig,[.044,.139,.644,.347],[-30.,292.,-62.,66.])
    plane=np.array([[.925,-.09],[.38,.215],[0.,.972]])
    groups=[("Cage",15.,82.,0.,["yoke"]),("Spine",102.,106.,0.,["spine"]),
            ("Rail",166.,110.,25.,["0_rail"]),("Block",218.,114.,-2.,["0_block"]),
            ("Stem",264.,119.,0.,["0_stem"])]
    for text,x,u,y,names in groups:
        project(ax,[index[k] for k in names],plane,(np.array([u,y,0.]),[x,7.]),
                {"Spine":108.3,"Rail":114.8,"Block":118.3,"Stem":121.3}.get(text))
        ax.text(x,54.,text,ha="center",fontsize=10.)
    project(ax,[index["0_rack"]],plane,(np.array([100.,-16.,0.]),[198.,-18.]),103.3)
    note(ax,"Rack",(213.,-33.),(245.,-33.))
    ax.text(-26.,-58.,"The second jaw turns 180° about X and uses a different rack length.",fontsize=9.3,color=GRAY)
    detail(fig,.711,.519,"C     Interchangeable fit models")
    ax=panel(fig,[.704,.14,.25,.348],[114.,266.,-72.,70.])
    for i,step in enumerate((True,False)):
        for p in assembly(0.,0.,step):
            if p.name in ("0_core","0_skin"):
                project(ax,[p],np.array([[1.,0.],[0.,0.],[0.,1.]]),
                        (np.zeros(3),np.array([i*72.,0.])))
        ax.text(155.+72*i,63.,("Stepped","Full")[i],ha="center",fontsize=10.)
    dim(ax,(176.,-22.),(176.,22.),"44",14.,True)
    dim(ax,(248.,-52.),(248.,52.),"104",14.,True)
    dim(ax,(126.,-52.),(170.,-52.),"44",-10.)
    dim(ax,(198.,-52.),(256.,-52.),"58",-10.)
    fig.add_artist(plt.Line2D([.043,.956],[.101,.101],transform=fig.transFigure,c="#9EB5BB",lw=.8))
    fig.text(.044,.057,"CAD silhouettes with selected sections highlighted. Output section at X = 89.1. Covers, servos, wiring and sensors omitted. Verify fit on the bench.",fontsize=9.7)
    return fig


def save(fig,name,preview):
    if preview:
        fig.savefig(ROOT/".local"/"fit"/(name+".png"),dpi=83)
    else:
        file=OUT/(name+".svg")
        fig.savefig(file,metadata={"Date":None})
        file.write_text("\n".join(line.rstrip() for line in file.read_text().splitlines())+"\n")
    plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--preview",action="store_true")
    p.add_argument("--view",choices=("sections","exploded","all"),default="all")
    args=p.parse_args()
    matplotlib.rcParams.update({"font.family":"DejaVu Sans","text.color":INK,
                                "svg.fonttype":"none","svg.hashsalt":"F39f","path.simplify":False})
    with Budget().reserve(50_000_000):
        if args.view in ("sections","all"):
            save(sections(),"hand_sections",args.preview)
        if args.view in ("exploded","all"):
            save(exploded(),"hand_exploded",args.preview)


if __name__=="__main__":
    main()
