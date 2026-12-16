// cxcloth08. Motion of material sections spanning a free sock.
// The axial, dihedral and friction laws follow robot/shell.py and
// robot/traction.py. Independent CPU implementation in double precision.
// SI units. No file, device, threading or rendering operations.
#include <algorithm>
#include <cmath>
#include <vector>
#include <limits>

namespace {

struct V {
    double x, y, z;
    V operator+(V p) const { return {x+p.x,y+p.y,z+p.z}; }
    V operator-(V p) const { return {x-p.x,y-p.y,z-p.z}; }
    V operator*(double b) const { return {x*b,y*b,z*b}; }
};
V get(const double *x) { return {x[0],x[1],x[2]}; }
double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
double norm(V a) { return std::sqrt(dot(a,a)); }
V unit(V a) { return a*(1./norm(a)); }
V cross(V a,V b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }

// The Python adapter validates all shapes, indices and constant arrays.
struct Model {
    int n, count, sub;
    double h, rho, elastic, tau_axial, tau_bend, kn, support, zeta, face_mu, floor_mu;
    double radius, skin, span, plane, gravity;
    const double *mass, *width, *bend, *sites;
};

// One station stores x, z, vx, vz, signed shear history on the support.
// One material site stores rest x, rest y, area, left station, right weight.
constexpr int DIM=5;
constexpr int OBS=24;
constexpr double CLOCK=.00025;
struct Edge {
    V slope, derivative;
    double angle, speed;
};
struct Scratch {
    std::vector<V> force;
    std::vector<Edge> edge;
    double strain=0., turn=0.;
    explicit Scratch(int n): force(n), edge(n-1) {}
};

// A station translates over its entire material width. The only nonzero
// dihedral angles are along transverse folds at interior stations.
double internal(const Model& m,const double *s,Scratch& w) {
    std::fill(w.force.begin(),w.force.end(),V{});
    double energy=0.;
    for (int i=0; i<m.n-1; ++i) {
        const double *a=s+i*DIM, *b=a+DIM;
        V e{b[0]-a[0],0.,b[1]-a[1]}, de{b[2]-a[2],0.,b[3]-a[3]};
        if (!(e.x>0.)) return std::numeric_limits<double>::infinity();
        const double l=norm(e), stretch=l/m.h-1.;
        const V t=e*(1./l), grad=V{-e.z,0.,e.x}*(1./(l*l));
        const double stiff=m.elastic*m.width[i];
        const V f=t*(stiff*(stretch+m.tau_axial*dot(t,de)/m.h));
        w.force[i]=w.force[i]+f;
        w.force[i+1]=w.force[i+1]-f;
        w.edge[i]={e,grad,std::atan2(e.z,e.x),dot(grad,de)};
        w.strain=std::max(w.strain,std::abs(stretch));
        energy+=.5*stiff*m.h*stretch*stretch;
    }
    for (int i=1; i<m.n-1; ++i) {
        const Edge& a=w.edge[i-1];
        const Edge& b=w.edge[i];
        const double turn=b.angle-a.angle;
        const double moment=m.bend[i]*(turn+m.tau_bend*(b.speed-a.speed));
        const V left=a.derivative*moment, right=b.derivative*moment;
        w.force[i-1]=w.force[i-1]-left;
        w.force[i]=w.force[i]+left+right;
        w.force[i+1]=w.force[i+1]-right;
        w.turn=std::max(w.turn,std::abs(turn));
        energy+=.5*m.bend[i]*turn*turn;
    }
    return energy;
}

struct Law {
    double kn, kt, cn, ct, mu;
    Law(double k,const Model& m,double friction):
        kn(k),kt(.5*k),cn(2.*m.zeta*std::sqrt(k*m.rho)),
        ct(2.*m.zeta*std::sqrt(.5*k*m.rho)),mu(friction) {}
};

// Per unit of material area. Normal damping and return to Coulomb disk.
// Rotate the old displacement by projecting onto the new tangent plane.
struct Response {
    V f, memory;
    double normal, shear;
    bool saturated;
    V rate;
};
Response pressure(const Law& law,double depth,V n,V velocity,V memory,double dt) {
    const double vn=dot(n,velocity);
    const double p=std::max(0.,law.kn*depth-law.cn*vn);
    const V rate=velocity-n*vn;
    V xi=memory-n*dot(memory,n)+rate*dt;
    V shear=xi*law.kt+rate*law.ct;
    const double q=norm(shear), limit=law.mu*p;
    if (q>limit) {
        shear=shear*(limit/q);
        const double h=norm(xi);
        if (h>0.) xi=xi*std::min(1.,limit/(law.kt*h));
    }
    return {n*p-shear,xi,p,std::min(q,limit),q>limit,rate};
}

void support(const Model& m,const Law& law,double *s,Scratch& w,double dt,double *row) {
    for (int i=0;i<m.n;++i) {
        double *p=s+DIM*i;
        w.force[i].z-=m.mass[i]*m.gravity;
        if (p[1] < m.plane) {
            auto r=pressure(law,m.plane-p[1],{0.,0.,1.},{p[2],0.,p[3]},{p[4],0.,0.},dt);
            const V f=r.f*(m.mass[i]/m.rho);
            w.force[i]=w.force[i]+f;
            p[4]=r.memory.x;
            row[22]+=f.x;
            row[23]+=f.z;
        } else p[4]=0.;
    }
}

double actual_x(const double *site,const double *s) {
    const double *p=s+DIM*int(site[3]);
    return p[0]+site[4]*(p[DIM]-p[0]);
}

// Sites sorted in material x. Abort on an overturned element so this
// search cannot step past a new fold.
int first_site(const Model& m,const double *s,double limit) {
    int l=0,r=m.count;
    while (l<r) {
        int j=(l+r)/2;
        if (actual_x(m.sites+DIM*j,s)<limit) l=j+1;
        else r=j;
    }
    return l;
}

// One pose carries cylinder center, unit axis, palm direction,
// center velocity and angular velocity at a 4 kHz exchange boundary.
int contact(const Model& m,const Law& law,const double *s,const double *pose,
            double zmax,Scratch& w,double *memory,int step,int pad,double dt,double t,double *out) {
    const V c0=get(pose), v=get(pose+9), omega=get(pose+12);
    const V c=c0+v*t;
    V a=get(pose+3), back=get(pose+6);
    a=unit(a+cross(omega,a)*t);
    back=unit(back+cross(omega,back)*t);
    const double h=c.z-zmax-std::abs(a.z)*(m.span+m.skin);
    const double r=m.radius+m.skin;
    // Bound the entire material relative to the plane through the nose.
    // No flat or heel contact is represented by this reduced model.
    if (back.z<=0. || (c.z-zmax)*back.z <=
            (r+m.span+m.skin)*std::hypot(back.x,back.y) || h<=m.radius) return 2;
    if (h>r) return 0;
    const double width=std::sqrt(std::max(0.,r*r-h*h))
                      +std::abs(a.x)*(m.span+m.skin)+1.e-12;
    const int begin=first_site(m,s,c.x-width), end=first_site(m,s,c.x+width);
    for (int j=begin; j<end; ++j) {
        const double *site=m.sites+DIM*j;
        const int l=int(site[3]);
        const double b=site[4], f=1.-b, area=site[2];
        const double *p=s+DIM*l, *q=p+DIM;
        const V point{f*p[0]+b*q[0], site[1], f*p[1]+b*q[1]};
        const V offset=point-c;
        const double axial=dot(a,offset);
        const V radial=offset-a*axial;
        const double length=norm(radial), dr=length-m.radius;
        const double cap=std::max(0.,std::abs(axial)-m.span);
        if (dr*dr+cap*cap >= m.skin*m.skin) continue;
        if (dr<=0. || dot(offset,back)>=0.) return 2;
        const double dist=std::sqrt(dr*dr+cap*cap);
        const V n=(radial*(dr/length)+a*std::copysign(cap,axial))*(1./dist);
        const V material{f*p[2]+b*q[2],0.,f*p[3]+b*q[3]};
        const V rel=material-v-cross(omega,point-c0);
        // The marker makes a skipped step an exact history reset without
        // visiting every separated sample on every integration step.
        double *hist=memory+4*j;
        const V prev=(hist[3]==step ? get(hist) : V{});
        auto value=pressure(law,m.skin-dist,n,rel,prev,dt);
        hist[0]=value.memory.x;
        hist[1]=value.memory.y;
        hist[2]=value.memory.z;
        hist[3]=step+1;
        const V force=value.f*area;
        w.force[l]=w.force[l]+force*f;
        w.force[l+1]=w.force[l+1]+force*b;
        const double normal=value.normal*area;
        out[0]+=normal;
        out[1]+=force.x;
        out[2]+=force.z;
        out[3]+=value.shear*area;
        if (value.saturated) out[4]+=normal;
        out[5]+=normal*norm(value.rate);
        out[6]+=normal*value.rate.x*(pad ? -1. : 1.);
    }
    return 0;
}

int run(const Model& m,int start,int count,const double *poses,double *s,double *hist,
        double *obs,double *frames) {
    const double dt=CLOCK/m.sub, eq=m.plane-m.gravity*m.rho/m.support;
    const Law hand(m.kn,m,m.face_mu), base(m.support,m,m.floor_mu);
    Scratch w(m.n);
    double mass=0.;
    for (int j=0;j<m.n;++j) mass+=m.mass[j];
    for (int k=0; k<count; ++k) {
        double *row=obs+OBS*k;
        std::fill(row,row+OBS,0.);
        w.strain=w.turn=0.;
        for (int u=0;u<m.sub;++u) {
            if (!std::isfinite(internal(m,s,w)) || w.strain>.05 || w.turn>.5) return 1;
            support(m,base,s,w,dt,row);
            double zmax=s[1];
            for (int j=1;j<m.n;++j) zmax=std::max(zmax,s[j*DIM+1]);
            for (int pad=0;pad<2;++pad) {
                int fail=contact(m,hand,s,poses+30*k+15*pad,zmax,w,hist+4*m.count*pad,
                                 (start+k)*m.sub+u,pad,dt,dt*u,row+7*pad);
                if (fail) return fail;
            }
            for (int j=0;j<m.n;++j) {
                double *p=s+DIM*j;
                p[2]+=dt*w.force[j].x/m.mass[j];
                p[3]+=dt*w.force[j].z/m.mass[j];
                p[0]+=dt*p[2];
                p[1]+=dt*p[3];
                if (!std::isfinite(p[0]+p[1]+p[4]) || p[2]*p[2]+p[3]*p[3] > 1.) return 3;
                row[17]=std::max(row[17],p[1]-eq);
                row[18]=std::max(row[18],eq-p[1]);
                row[21]=std::max(row[21],p[2]*p[2]+p[3]*p[3]);
            }
        }
        for (int j=0;j<14;++j) row[j]/=m.sub;
        row[22]/=m.sub;
        row[23]/=m.sub;
        row[14]=s[0];
        for (int j=0;j<m.n;++j) row[15]+=m.mass[j]*(s[j*DIM]-m.h*j)/mass;
        row[16]=s[1]-eq;
        row[19]=w.strain;
        row[20]=w.turn;
        row[21]=std::sqrt(row[21]);
        if (k%20==0) std::copy_n(s,DIM*m.n,frames+(k/20)*DIM*m.n);
    }
    return 0;
}
} // namespace

extern "C" int cx_strip(const Model *m,int start,int count,const double *pose,double *s,
                        double *hist,double *obs,double *frames) {
    try {
        return run(*m,start,count,pose,s,hist,obs,frames);
    } catch (...) { return 4; }
}

extern "C" double cx_strip_energy(const Model *m,const double *s,double *force) {
    try {
        Scratch w(m->n);
        const double u=internal(*m,s,w);
        for (int j=0;j<m->n;++j) {
            force[2*j]=w.force[j].x;
            force[2*j+1]=w.force[j].z;
        }
        return u;
    } catch (...) { return std::numeric_limits<double>::infinity(); }
}
