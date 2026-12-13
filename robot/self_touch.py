"""Cloth contact in material and world space with bounded broad-phase reuse."""
import numpy as np
from typing import Any
import warp as wp
from . import reduction

from .shell import Operator
from .traction import friction


@wp.func
def segment(x:wp.vec3,a:wp.vec3,b:wp.vec3):
    return wp.clamp(wp.dot(x-a,b-a)/wp.max(wp.length_sq(b-a),1.e-20),0.,1.)


@wp.func
def bary(x:wp.vec3,a:wp.vec3,b:wp.vec3,c:wp.vec3):
    """Barycentric weights of the closest point on a closed triangle."""
    ab=b-a
    ac=c-a
    n=wp.cross(ab,ac)
    h=n/wp.max(wp.length_sq(n),1.e-23)
    p=wp.dot(wp.cross(x-a,ac),h)
    q=wp.dot(wp.cross(ab,x-a),h)
    if p>=0. and q>=0. and p+q<=1.:
        return wp.vec3(1.-p-q,p,q)
    s=segment(x,a,b)
    t=segment(x,b,c)
    u=segment(x,c,a)
    da=wp.length_sq(x-a-s*(b-a))
    db=wp.length_sq(x-b-t*(c-b))
    dc=wp.length_sq(x-c-u*(a-c))
    if da<=db and da<=dc:
        return wp.vec3(1.-s,s,0.)
    if db<=dc:
        return wp.vec3(0.,1.-t,t)
    return wp.vec3(u,0.,1.-u)


@wp.kernel
def refresh(x:wp.array(dtype=wp.vec3d),origin:wp.array(dtype=wp.vec3),
            tri:wp.array(dtype=wp.vec3i),edge:wp.array(dtype=wp.vec2i),
            tlo:wp.array(dtype=wp.vec3),thi:wp.array(dtype=wp.vec3),
            elo:wp.array(dtype=wp.vec3),ehi:wp.array(dtype=wp.vec3)):
    k=wp.tid()
    if k<origin.shape[0]:
        origin[k]=wp.vec3(x[k])
    if k<tri.shape[0]:
        f=tri[k]
        a=wp.vec3(x[f[0]])
        b=wp.vec3(x[f[1]])
        c=wp.vec3(x[f[2]])
        tlo[k]=wp.min(a,wp.min(b,c))
        thi[k]=wp.max(a,wp.max(b,c))
    if k<edge.shape[0]:
        e=edge[k]
        d=wp.vec3(x[e[0]])
        h=wp.vec3(x[e[1]])
        elo[k]=wp.min(d,h)
        ehi[k]=wp.max(d,h)


@wp.kernel
def search_faces(tree:wp.uint64,tri:wp.array(dtype=wp.vec3i),
                 origin:wp.array(dtype=wp.vec3),rest:wp.array(dtype=wp.vec3),
                 gap:float,local:float,mat:wp.array(dtype=wp.vec3),skin:float,thick:float,
                 pairs:wp.array2d(dtype=int),high:wp.array(dtype=float)):
    i=wp.tid()
    x=origin[i]
    q=wp.bvh_query_aabb(tree,x-wp.vec3(gap),x+wp.vec3(gap))
    j=int(-1)
    n=int(0)
    while wp.bvh_query_next(q,j):
        f=tri[j]
        if i!=f[0] and i!=f[1] and i!=f[2]:
            a=origin[f[0]]
            b=origin[f[1]]
            c=origin[f[2]]
            z=bary(x,a,b,c)
            d=x-z[0]*a-z[1]*b-z[2]*c
            radius=gap
            neighborhood=local
            if mat.shape[0]>1:
                h=mat[i][0]+mat[f[0]][0]
                radius=h+skin
                neighborhood=local*(h/thick)
            if wp.length_sq(d)<=radius*radius:
                ra=rest[f[0]]
                rb=rest[f[1]]
                rc=rest[f[2]]
                w=bary(rest[i],ra,rb,rc)
                rest_delta=rest[i]-w[0]*ra-w[1]*rb-w[2]*rc
                if wp.length_sq(rest_delta)>neighborhood*neighborhood:
                    n+=1
                    if n<pairs.shape[1]:
                        pairs[i,n]=j
    pairs[i,0]=wp.min(n,pairs.shape[1]-1)
    wp.atomic_max(high,0,float(n))


@wp.kernel
def search_edges(tree:wp.uint64,edge:wp.array(dtype=wp.vec2i),lo:wp.array(dtype=wp.vec3),
                 hi:wp.array(dtype=wp.vec3),origin:wp.array(dtype=wp.vec3),
                 rest:wp.array(dtype=wp.vec3),gap:float,local:float,
                 mat:wp.array(dtype=wp.vec3),skin:float,thick:float,pairs:wp.array2d(dtype=int),high:wp.array(dtype=float)):
    i=wp.tid()
    a=edge[i][0]
    b=edge[i][1]
    q=wp.bvh_query_aabb(tree,lo[i]-wp.vec3(gap),hi[i]+wp.vec3(gap))
    j=int(-1)
    n=int(0)
    while wp.bvh_query_next(q,j):
        if j>i:
            c=edge[j][0]
            d=edge[j][1]
            if a!=c and a!=d and b!=c and b!=d:
                pt=wp.closest_point_edge_edge(origin[a],origin[b],origin[c],origin[d],1.e-14)
                radius=gap
                neighborhood=local
                if mat.shape[0]>1:
                    h=mat[a][0]+mat[c][0]
                    radius=h+skin
                    neighborhood=local*(h/thick)
                if pt[2]<=radius:
                    r=wp.closest_point_edge_edge(rest[a],rest[b],rest[c],rest[d],1.e-14)
                    if r[2]>neighborhood:
                        n+=1
                        if n<pairs.shape[1]:
                            pairs[i,n]=j
    pairs[i,0]=wp.min(n,pairs.shape[1]-1)
    wp.atomic_max(high,1,float(n))


@wp.kernel
def on_faces(x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),force:wp.array(dtype=Any),
             mass:wp.array(dtype=float),tri:wp.array(dtype=wp.vec3i),pairs:wp.array2d(dtype=int),
             thick:float,kn_m:float,zeta:float,mat:wp.array(dtype=wp.vec3),stiffness:float,
             mu:float,dt:float,peers:wp.array2d(dtype=int),slips:wp.array2d(dtype=wp.vec3),high:wp.array(dtype=float),fault:wp.array(dtype=float)):
    i=wp.tid()
    p=wp.vec3(x[i])
    ids=wp.vec2i(-1,-1)
    d=wp.vec2(thick,thick)
    w0=wp.vec3()
    w1=wp.vec3()
    for k in range(pairs[i,0]):
        j=pairs[i,k+1]
        t=tri[j]
        a=wp.vec3(x[t[0]])
        b=wp.vec3(x[t[1]])
        c=wp.vec3(x[t[2]])
        w=bary(p,a,b,c)
        delta=p-w[0]*a-w[1]*b-w[2]*c
        dist=wp.length(delta)
        radius=thick
        if mat.shape[0]>1:
            radius=mat[i][0]+mat[t[0]][0]
        if dist<radius:
            # Rank by penetration when the candidate layers differ.
            dist+=thick-radius
            if wp.dot(delta,wp.cross(b-a,c-a))>=0.:
                if dist<d[0] or (dist==d[0] and j<ids[0]):
                    ids[0]=j
                    d[0]=dist
                    w0=w
            elif dist<d[1] or (dist==d[1] and j<ids[1]):
                ids[1]=j
                d[1]=dist
                w1=w
    for side in range(2):
        active=ids[side]
        if active>=0:
            face=tri[active]
            l=face[0]
            m=face[1]
            r=face[2]
            weight=wp.where(side==0,w0,w1)
            normal=wp.normalize(p-weight[0]*wp.vec3(x[l])-weight[1]*wp.vec3(x[m])-weight[2]*wp.vec3(x[r]))
            relative=v[i]-(weight[0]*v[l]+weight[1]*v[m]+weight[2]*v[r])
            # Each side contributes half of the tributary area. Limit duplicate
            # edge and corner reactions by keeping the closest facet per side.
            stiffness_mass=kn_m
            previous=slips[i,side]
            if mat.shape[0]>1:
                stiffness_mass=stiffness/mat[i][1]
                neighbor=int(mat[l][2])
                if neighbor!=peers[i,side]:
                    previous=wp.vec3()
                peers[i,side]=neighbor
                wp.atomic_max(high,7,(thick-d[side])/(mat[i][0]+mat[l][0]))
            touch,history=friction(normal,relative,thick-d[side],mass[i]*.5,
                                   stiffness_mass*mass[i],zeta,mu,dt,previous)
            load=touch*.5
            slips[i,side]=history
            reduction.add(force,i,load,fault)
            reduction.add(force,l,-(load*weight[0]),fault)
            reduction.add(force,m,-(load*weight[1]),fault)
            reduction.add(force,r,-(load*weight[2]),fault)
            wp.atomic_max(high,2,thick-d[side])
            wp.atomic_max(high,4,wp.length(load))
        else:
            slips[i,side]=wp.vec3()


@wp.kernel
def on_edges(x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),force:wp.array(dtype=Any),
             mass:wp.array(dtype=float),edge:wp.array(dtype=wp.vec2i),pairs:wp.array2d(dtype=int),
             thick:float,kn_m:float,zeta:float,mat:wp.array(dtype=wp.vec3),stiffness:float,
             high:wp.array(dtype=float),fault:wp.array(dtype=float)):
    i=wp.tid()
    for k in range(pairs[i,0]):
        j=pairs[i,k+1]
        a=edge[i][0]
        b=edge[i][1]
        c=edge[j][0]
        d=edge[j][1]
        p=wp.vec3(x[a])
        q=wp.vec3(x[b])
        r=wp.vec3(x[c])
        z=wp.vec3(x[d])
        w=wp.closest_point_edge_edge(p,q,r,z,1.e-14)
        s=w[0]
        t=w[1]
        radius=thick
        stiffness_mass=kn_m
        if mat.shape[0]>1:
            radius=mat[a][0]+mat[c][0]
            stiffness_mass=.5*stiffness*(1./mat[a][1]+1./mat[c][1])
        if w[2]<radius:
            wp.atomic_max(high,3,radius-w[2])
            if mat.shape[0]>1:
                wp.atomic_max(high,7,(radius-w[2])/radius)
            # The endpoints have already been resolved in on_faces. This term
            # protects edge interiors when even the closest vertices are clear.
            if w[2]<radius*.85 and wp.min(s,t)>.0001 and wp.max(s,t)<.9999:
                normal=wp.normalize(p+s*(q-p)-r-t*(z-r))
                rel=v[a]+s*(v[b]-v[a])-v[c]-t*(v[d]-v[c])
                meff=1./((1.-s)*(1.-s)/mass[a]+s*s/mass[b]+(1.-t)*(1.-t)/mass[c]+t*t/mass[d])
                force_n=meff*wp.max(0.,stiffness_mass*(.85*radius-w[2])-2.*zeta*wp.sqrt(stiffness_mass)*wp.dot(normal,rel))
                load=normal*force_n
                reduction.add(force,a,(1.-s)*load,fault)
                reduction.add(force,b,s*load,fault)
                reduction.add(force,c,-((1.-t)*load),fault)
                reduction.add(force,d,-(t*load),fault)
                wp.atomic_max(high,5,force_n)


@wp.kernel
def bound_displacement(x:wp.array(dtype=wp.vec3d),origin:wp.array(dtype=wp.vec3),high:wp.array(dtype=float)):
    i=wp.tid()
    wp.atomic_max(high,6,wp.length(wp.vec3(x[i])-origin[i]))


class SelfTouch(Operator):
    def __init__(self,c,s):
        self.c=c
        self.thick=2.*c["radius"]
        self.skin=c.get("skin",.0018)
        self.period=c.get("refit",20)
        self.local=c.get("local",self.thick*1.01)
        self.rest=wp.array(s.sheet.vertices,dtype=wp.vec3)
        self.origin=wp.zeros_like(self.rest)
        self.edge=wp.array(s.sheet.edges,dtype=wp.vec2i)
        self.bounds=[wp.zeros(n,dtype=wp.vec3) for n in (len(s.faces),len(s.faces),len(self.edge),len(self.edge))]
        self.faces=wp.zeros((len(s.x),c.get("vf",32)+1),dtype=int)
        self.edges=wp.zeros((len(self.edge),c.get("ee",48)+1),dtype=int)
        self.slip=wp.zeros((len(s.x),2),dtype=wp.vec3)
        self.high=wp.zeros(8,dtype=float)
        self.peers=wp.zeros((len(s.x),2),dtype=int)
        self.n=max(len(self.edge),len(s.faces),len(s.x))
        self.update(s)
        self.ft=wp.Bvh(*self.bounds[:2])
        self.et=wp.Bvh(*self.bounds[2:])

    def update(self,s):
        wp.launch(refresh,self.n,inputs=[s.x,self.origin,s.faces,self.edge,*self.bounds])

    def reset(self,s):
        self.high.zero_()
        self.slip.zero_()
        self.peers.zero_()

    def before(self,s,i):
        if i%self.period==0:
            self.update(s)
            self.ft.refit()
            self.et.refit()
            args=[self.origin,self.rest,self.thick+self.skin,self.local,s.material,self.skin,self.thick]
            wp.launch(search_faces,len(s.x),inputs=[self.ft.id,s.faces,*args,self.faces,self.high])
            wp.launch(search_edges,len(self.edge),inputs=[self.et.id,self.edge,*self.bounds[2:],*args,self.edges,self.high])
        state=[s.x,s.v,s.force,s.mass]
        stiffness=self.c.get("layer_stiffness",self.c["stiffness"])
        law=[self.thick,stiffness/self.c["density"],self.c["damping"],s.material,stiffness]
        wp.launch(on_faces,len(s.x),inputs=[*state,s.faces,self.faces,*law,self.c["layer_mu"],s.dt,self.peers,self.slip,self.high,s.high])
        wp.launch(on_edges,len(self.edge),inputs=[*state,self.edge,self.edges,*law,self.high,s.high])

    def after(self,s,i):
        wp.launch(bound_displacement,len(s.x),inputs=[s.x,self.origin,self.high])

    def score(self,s,m,events):
        vf,ee,indent,edge,load,push,travel,normalized=self.high.numpy()
        if vf>=self.faces.shape[1] or ee>=self.edges.shape[1]:
            events.append("overflow")
        if 2.*travel>=self.skin:
            events.append("stale")
        if normalized>.5 or max(indent,edge)>.5*self.thick:
            events.append("self_penetration")
        m.update(vf_max=int(vf),ee_max=int(ee),vf_indent_mm=1000*indent,ee_indent_mm=1000*edge,
                 closest_mm=1000*(self.thick-max(indent,edge)) if max(indent,edge)>0 else None,
                 vf_N=load,ee_N=push,travel_mm=1000*travel)
        if "strata" in self.c:
            m.pop("closest_mm")
            m["max_normalized_indent"]=normalized
