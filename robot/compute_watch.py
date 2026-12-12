"""Per-step diagnostics in the same CUDA graph as the solver."""
import warp as wp


@wp.kernel
def audit(pos: wp.array2d(dtype=wp.vec3),
          lengths: wp.array2d(dtype=wp.float32),
          initial: wp.array(dtype=wp.vec3),
          rest: wp.array(dtype=wp.float32),
          q: wp.array2d(dtype=wp.float32),
          v: wp.array2d(dtype=wp.float32),
          efc: wp.array(dtype=wp.int32),
          contacts: wp.array(dtype=wp.int32),
          warnings: wp.array(dtype=wp.int32),
          high: wp.array(dtype=wp.float32)):
    i,j = wp.tid()
    if j < pos.shape[1]:
        wp.atomic_max(high,0,wp.length(pos[i,j]-initial[j]))
    if j < lengths.shape[1]:
        wp.atomic_max(high,1,wp.abs(lengths[i,j]/rest[j]-1.0))
    if j < q.shape[1]:
        if not wp.isfinite(q[i,j]):
            wp.atomic_max(high,2,1.0)
    if j < v.shape[1]:
        if not wp.isfinite(v[i,j]):
            wp.atomic_max(high,2,1.0)
    if j == 0:
        wp.atomic_max(high,3,float(efc[i]))
        wp.atomic_max(high,4,float(contacts[0]))
        wp.atomic_max(high,5,float(warnings[i]))
