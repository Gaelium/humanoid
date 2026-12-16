// Contact-free equilibrium in SI units. Independent CPU implementation.
// See equilibrium.py for the validated buffers and protocol03.md for scope.
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using Field = Eigen::Matrix<double, 3, Eigen::Dynamic>;
using Sparse = Eigen::SparseMatrix<double>;
using Vector = Eigen::VectorXd;
using Jacobian = std::array<V, 4>;
using Hessian = std::array<M, 16>;

M cross_matrix(const V& x) {
    M t;
    t << 0., -x.z(), x.y(), x.z(), 0., -x.x(), -x.y(), x.x(), 0.;
    return t;
}

// Columns are 3D point coordinates. Each material angle has one Jacobian
// block and a geometric Hessian block per point pair in its stencil.
template<bool build>
double turn(const Field& x, const int* h, Jacobian& out) {
    V p=x.col(h[0])-x.col(h[2]), q=x.col(h[1])-x.col(h[2]), e=x.col(h[3])-x.col(h[2]);
    V n=e.cross(p), m=q.cross(e);
    const double nn=n.squaredNorm(), mm=m.squaredNorm(), ee=e.squaredNorm();
    if (std::min({nn, mm, ee}) <= 1e-30) return std::numeric_limits<double>::infinity();
    double length=std::sqrt(ee);
    if constexpr (build) {
        out[0]=(-length/nn)*n;
        out[1]=(-length/mm)*m;
        out[3]=-(e.dot(p)*out[0]+e.dot(q)*out[1])/ee;
        out[2]=-out[0]-out[1]-out[3];
    }
    return std::atan2(e.dot(n.cross(m))/length, n.dot(m));
}

void geometric_turn(const Field& x, const int* h, const Jacobian& g, Hessian& out) {
    V p=x.col(h[0])-x.col(h[2]), q=x.col(h[1])-x.col(h[2]), e=x.col(h[3])-x.col(h[2]);
    double ee=e.squaredNorm(), length=std::sqrt(ee), a=p.dot(e)/ee, b=q.dot(e)/ee;
    // Differentiate -|e| n/|n|² using the signed normal gradients g.
    M dp=(2*g[0]*g[0].transpose()-g[0].squaredNorm()*M::Identity())/length;
    M dq=(2*g[1]*g[1].transpose()-g[1].squaredNorm()*M::Identity())/length;
    M ce=cross_matrix(e), cp=cross_matrix(p), cq=cross_matrix(q);
    for (int j=0; j<4; ++j) {
        int P=(j==0)-(j==2), Q=(j==1)-(j==2), E=(j==3)-(j==2);
        out[j]=dp*(P*ce-E*cp)+(double(E)/ee)*g[0]*e.transpose();
        out[4+j]=dq*(E*cq-Q*ce)+(double(E)/ee)*g[1]*e.transpose();
        V da=(P*e+E*(p-2*a*e))/ee, db=(Q*e+E*(q-2*b*e))/ee;
        out[12+j]=-a*out[j]-b*out[4+j]-g[0]*da.transpose()-g[1]*db.transpose();
        out[8+j]=-out[j]-out[4+j]-out[12+j];
    }
}

// Borrowed C-contiguous buffers whose lifetimes are managed by Python.
struct Input {
    int n, nt, nh;
    const int *free_id, *tri, *hinge, *row, *col;
    const double *mass, *area, *derivative, *stiffness;
    double c11, c22, c12, shear;
};

// Pattern known before a solve. Store a sparse lower block triangle and
// fill each 3x3 entry directly from its local block number on every step.
struct System {
    const Input& a;
    int nf;
    Sparse H;
    Vector gradient, inertia, theta;
    std::vector<Jacobian> jac;
    std::vector<int> offset;
    std::vector<M> blocks;
    std::vector<std::array<int, 9>> face_id;
    std::vector<std::array<int, 16>> turn_id;

    explicit System(const Input& input) :
        a(input), nf(1+*std::max_element(a.free_id,a.free_id+a.n)), H(3*nf,3*nf),
        gradient(3*nf), inertia(3*nf), theta(a.nh), jac(a.nh), offset(nf+1),
        face_id(a.nt), turn_id(a.row[a.nh]) {
        if (nf < 1) throw std::invalid_argument("All vertices are fixed");
        for (int i=0; i<a.n; ++i)
            if (a.free_id[i]>=0) inertia.segment<3>(a.free_id[i]*3).setConstant(a.mass[i]);

        std::vector<std::vector<int>> rows(nf);
        for (int i=0; i<nf; ++i) rows[i].push_back(i);
        // Record structure, then resolve each local block to an offset.
        auto stamp = [&](const int* p, const int* q, int count, int* slot, bool resolve) {
            for (int r=0; r<count; ++r) for (int c=0; c<count; ++c) {
                int i=a.free_id[p[r]], j=a.free_id[q[c]];
                int& id=slot[r*count+c];
                if (i<j || j<0) { id=-1; continue; }
                auto& list=rows[j];
                if (resolve)
                    id=offset[j]+int(std::lower_bound(list.begin(),list.end(),i)-list.begin());
                else list.push_back(i);
            }
        };
        for (bool resolve : {false, true}) {
            for (int i=0; i<a.nt; ++i)
                stamp(a.tri+3*i,a.tri+3*i,3,face_id[i].data(),resolve);
            for (int i=0; i<a.nh; ++i) for (int k=a.row[i]; k<a.row[i+1]; ++k)
                stamp(a.hinge+4*i,a.hinge+4*a.col[k],4,turn_id[k].data(),resolve);
            if (!resolve) for (int j=0; j<nf; ++j) {
                auto& list=rows[j];
                std::sort(list.begin(),list.end());
                list.erase(std::unique(list.begin(),list.end()),list.end());
                offset[j+1]=offset[j]+int(list.size());
            }
        }
        blocks.resize(offset.back());
        H.reserve(9*offset.back());
        for (int j=0; j<nf; ++j) for (int c=0; c<3; ++c) {
            H.startVec(3*j+c);
            for (int i : rows[j]) for (int r=0; r<3; ++r)
                H.insertBack(3*i+r,3*j+c)=0.;
        }
        H.finalize();
    }

    void fill(double shift) {
        double* ptr=H.valuePtr();
        for (int j=0; j<nf; ++j) for (int c=0; c<3; ++c) {
            double* diag=ptr+c;
            for (int k=offset[j]; k<offset[j+1]; ++k) {
                Eigen::Map<V> col(ptr);
                col=blocks[k].col(c);
                ptr+=3;
            }
            *diag+=shift*inertia[3*j+c];
        }
    }

    template<bool build>
    double energy(const Field& x) {
        if constexpr (build) {
            std::fill(blocks.begin(),blocks.end(),M::Zero());
            gradient.setZero();
        }
        double potential=0.;
        for (int i=0; i<a.n; ++i) {
            double weight=9.81*a.mass[i];
            potential+=weight*x(2,i);
            if constexpr (build) if (a.free_id[i]>=0) gradient[3*a.free_id[i]+2]+=weight;
        }
        for (int t=0; t<a.nt; ++t) {
            const int* vertex=a.tri+3*t;
            const double* d=a.derivative+6*t;
            V left=x.col(vertex[1])-x.col(vertex[0]), right=x.col(vertex[2])-x.col(vertex[0]);
            V u=d[2]*left+d[4]*right, v=d[3]*left+d[5]*right;
            double eu=.5*(u.squaredNorm()-1.), ev=.5*(v.squaredNorm()-1.), gamma=u.dot(v);
            double su=eu*a.c11+ev*a.c12, sv=eu*a.c12+ev*a.c22, sg=gamma*a.shear;
            potential+=.5*a.area[t]*(eu*su+ev*sv+gamma*sg);
            if constexpr (build) {
                M strain[3], C;
                C << a.c11,a.c12,0.,a.c12,a.c22,0.,0.,0.,a.shear;
                for (int i=0; i<3; ++i) {
                    double du=d[2*i], dv=d[2*i+1];
                    strain[i].col(0)=du*u;
                    strain[i].col(1)=dv*v;
                    strain[i].col(2)=du*v+dv*u;
                    int j=a.free_id[vertex[i]];
                    if (j>=0) gradient.segment<3>(3*j)+=a.area[t]*strain[i]*V(su,sv,sg);
                }
                for (int i=0; i<3; ++i) for (int j=0; j<3; ++j) {
                    int slot=face_id[t][3*i+j];
                    if (slot<0) continue;
                    double geo=d[2*i]*(d[2*j]*su+d[2*j+1]*sg)
                              +d[2*i+1]*(d[2*j]*sg+d[2*j+1]*sv);
                    blocks[slot]+=a.area[t]*(strain[i]*C*strain[j].transpose()+geo*M::Identity());
                }
            }
        }
        for (int h=0; h<a.nh; ++h) {
            theta[h]=turn<build>(x,a.hinge+4*h,jac[h]);
            if (!std::isfinite(theta[h])) return std::numeric_limits<double>::infinity();
        }
        for (int h=0; h<a.nh; ++h) {
            double torque=0.;
            int diag=-1;
            for (int k=a.row[h]; k<a.row[h+1]; ++k) {
                int other=a.col[k];
                torque+=a.stiffness[k]*theta[other];
                if constexpr (build) {
                    if (other==h) diag=k;
                    for (int i=0; i<4; ++i) for (int j=0; j<4; ++j) {
                        int slot=turn_id[k][4*i+j];
                        if (slot>=0)
                            blocks[slot]+=a.stiffness[k]*jac[h][i]*jac[other][j].transpose();
                    }
                }
            }
            potential+=.5*theta[h]*torque;
            if constexpr (build) {
                if (diag<0) continue;  // A zero row on an entirely fixed patch.
                const int* vertex=a.hinge+4*h;
                for (int i=0; i<4; ++i) {
                    int j=a.free_id[vertex[i]];
                    if (j>=0) gradient.segment<3>(3*j)+=torque*jac[h][i];
                }
                Hessian local;
                geometric_turn(x,vertex,jac[h],local);
                for (int i=0; i<16; ++i) {
                    int slot=turn_id[diag][i];
                    if (slot>=0) blocks[slot]+=torque*local[i];
                }
            }
        }
        return potential;
    }
};

} // namespace

// Derivative probe, also used for the independent unit tests.
extern "C" int cx_probe(const Input* model, const double* xyz, const double* direction,
                        double* energy, double* grad, double* product) {
    try {
        System s(*model);
        *energy=s.energy<true>(Eigen::Map<const Field>(xyz,3,model->n));
        if (!std::isfinite(*energy)) return -2;
        s.fill(0.);
        Eigen::Map<Vector>(grad,s.nf*3)=s.gradient;
        Eigen::Map<Vector>(product,s.nf*3)=s.H.selfadjointView<Eigen::Lower>()
                                          *Eigen::Map<const Vector>(direction,s.nf*3);
        return 0;
    } catch (...) { return -1; }
}

// Solve (H + shift*M) step = -gradient by sparse LDLT. The shift is a
// numerical regularizer. Iterations do not represent elapsed physical time.
extern "C" int cx_settle(const Input* model, double* xyz, int cap, double tolerance,
                         double shift, double step_limit, double* log, int* used) {
    try {
        System s(*model);
        Eigen::Map<Field> output(xyz,3,model->n);
        Field x=output, trial=x;
        Eigen::SimplicialLDLT<Sparse> solver;
        solver.analyzePattern(s.H);
        for (int iteration=0; iteration<=cap; ++iteration) {
            double potential=s.energy<true>(x);
            if (!std::isfinite(potential) || !s.gradient.allFinite()) return -2;
            double residual=0.;
            for (int i=0; i<s.nf; ++i)
                residual=std::max(residual,s.gradient.segment<3>(3*i).norm()/s.inertia[3*i]);
            *used=iteration+1;
            double* row=log+8*iteration;
            row[0]=potential;
            row[1]=residual;
            if (residual<=tolerance) shift=0.;
            else if (iteration==cap) return 1;
            bool advanced=false;
            for (int retry=0; retry<=22 && shift<=1e15; ++retry) {
                if (retry) shift=std::max(100.,shift*4.);
                row[2]=shift;
                row[6]+=1;
                s.fill(shift);
                solver.factorize(s.H);
                bool positive=solver.info()==Eigen::Success && solver.vectorD().allFinite()
                              && solver.vectorD().minCoeff()>0.;
                if (residual<=tolerance) return positive ? 0 : 3;
                if (!positive) continue;
                Vector step=solver.solve(-s.gradient);
                double slope=s.gradient.dot(step);
                if (solver.info()!=Eigen::Success || !step.allFinite() || !(slope<0.)) continue;
                double dmax=0.;
                for (int i=0; i<s.nf; ++i)
                    dmax=std::max(dmax,step.segment<3>(3*i).norm());
                double alpha=std::min(1.,step_limit/dmax);
                for (int half=0; half<=24 && dmax*alpha>1e-15; ++half) {
                    for (int i=0; i<model->n; ++i) {
                        int j=model->free_id[i];
                        if (j>=0) trial.col(i)=x.col(i)+alpha*step.segment<3>(3*j);
                    }
                    double next=s.energy<false>(trial);
                    double allowance=1e-14*std::max(1e-10,std::abs(potential));
                    if (std::isfinite(next) && next<=potential+1e-4*alpha*slope+allowance) {
                        double squared=s.inertia.dot(step.cwiseAbs2());
                        double expected=-alpha*slope*(1.-.5*alpha)+.5*alpha*alpha*shift*squared;
                        double ratio=(potential-next)/expected;
                        row[3]=alpha;
                        row[4]=dmax*alpha;
                        row[5]=ratio;
                        x.swap(trial);
                        output=x;
                        if (ratio>.75 && alpha>=.75) shift=shift<3. ? 0. : shift/3.;
                        else if (ratio<.25 || alpha<.25) shift=std::max(100.,shift*2.);
                        advanced=true;
                        break;
                    }
                    alpha*=.5;
                    row[7]+=1;
                }
                if (advanced) break;
            }
            if (!advanced) return 2;
        }
        return 1;
    } catch (...) { return -1; }
}
