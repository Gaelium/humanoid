// MuJoCo 4.1.0 only. Select the native single-point routine for two
// capsule/cylinder pairs. No writes to the shared model or to engine files.
#include <mujoco/mujoco.h>

namespace {
constexpr int A = mjGEOM_CAPSULE;
constexpr int B = mjGEOM_CYLINDER;
static_assert(A < B);
mjfCollision prior = nullptr;
const mjModel* setup = nullptr;
int plate, left, right;
int calls[2];

int dispatch(const mjModel* m, mjData* d, mjPreContact* contacts,
             int a, int b, mjtNum margin) {
  if (m == setup && b == plate && (a == left || a == right)) {
    // A shallow copy shares the read-only geometry arrays. The options
    // are embedded by value. Invoke the original function directly.
    mjModel local = *m;
    local.opt.disableflags |= mjDSBL_MULTICCD;
    ++calls[a == left ? 0 : 1];
    return prior(&local, d, contacts, a, b, margin);
  }
  return prior(m, d, contacts, a, b, margin);
}
}  // namespace

extern "C" int rail_install(const mjModel* m) {
  if (mj_version() != mjVERSION_HEADER || mj_version() != 4001000) return 1;
  if (setup || !m || !mjCOLLISIONFUNC[A][B]) return 2;
  if (m->opt.disableflags & mjDSBL_MULTICCD) return 3;
  int p = mj_name2id(m, mjOBJ_GEOM, "ceramic");
  int l = mj_name2id(m, mjOBJ_GEOM, "rail1");
  int r = mj_name2id(m, mjOBJ_GEOM, "rail-1");
  if (p < 0 || l < 0 || r < 0 || m->geom_type[p] != B ||
      m->geom_type[l] != A || m->geom_type[r] != A) return 4;
  plate = p;
  left = l;
  right = r;
  calls[0] = calls[1] = 0;
  prior = mjCOLLISIONFUNC[A][B];
  setup = m;
  mjCOLLISIONFUNC[A][B] = dispatch;
  return 0;
}

extern "C" int rail_restore(int* counts) {
  if (!setup || mjCOLLISIONFUNC[A][B] != dispatch) return 1;
  mjCOLLISIONFUNC[A][B] = prior;
  setup = nullptr;
  prior = nullptr;
  counts[0] = calls[0];
  counts[1] = calls[1];
  return 0;
}
