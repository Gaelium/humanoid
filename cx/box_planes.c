/* Conservative pre-screen on MuJoCo row-major matrices.
   Only reject along a separating face normal or bounding sphere.
   The original numerical routine still checks every selected pair. */
#include <math.h>
#include <stdint.h>

static inline double extent(const double *normal, const double *m, const double *s) {
    double radius = 0.;
    for (int a=0; a<3; ++a)
        radius += s[a]*fabs(normal[0]*m[a]+normal[1]*m[3+a]+normal[2]*m[6+a]);
    return radius;
}

static inline int outside(const double *ma, const double *mb, const double *sa,
                          const double *sb, const double *d, double limit) {
    for (int a=0; a<3; ++a) {
        const double n[3] = {ma[a],ma[3+a],ma[6+a]};
        const double distance = fabs(n[0]*d[0]+n[1]*d[1]+n[2]*d[2]);
        if (distance > sa[a]+extent(n,mb,sb)+limit) return 1;
    }
    return 0;
}

int visible_pairs(int count, int ngeom, const int32_t *first, const int32_t *second,
                  const double *size, const double *radius, const double *pos,
                  const double *mat, double limit, int32_t *ids) {
    int kept = 0;
    for (int k=0; k<count; ++k) {
        const int i=first[k], j=second[k];
        if (i<0 || i>=j || j>=ngeom) return -1;
        const double bound = radius[i]+radius[j]+limit;
        double d[3], squared=0.;
        for (int q=0; q<3; ++q) {
            d[q]=pos[3*i+q]-pos[3*j+q];
            squared+=d[q]*d[q];
        }
        if (squared>bound*bound) continue;
        if (outside(mat+9*i,mat+9*j,size+3*i,size+3*j,d,limit)) continue;
        if (outside(mat+9*j,mat+9*i,size+3*j,size+3*i,d,limit)) continue;
        ids[kept++]=k;
    }
    return kept;
}
