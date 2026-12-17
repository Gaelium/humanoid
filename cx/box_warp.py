"""Conservative parallel pruning for archived rigid geometry only.

All candidates must still pass through the unchanged native pair tests.
"""
import warp as wp


@wp.func
def extent(axis:wp.vec3d,fit:wp.vec3d,pose:wp.array3d(dtype=wp.vec3d),k:int,j:int):
    return (fit[0]*wp.abs(wp.dot(axis,pose[k,j,1]))+
            fit[1]*wp.abs(wp.dot(axis,pose[k,j,2]))+
            fit[2]*wp.abs(wp.dot(axis,pose[k,j,3])))


@wp.kernel
def classify(pose:wp.array3d(dtype=wp.vec3d),size:wp.array(dtype=wp.vec3d),
             radius:wp.array(dtype=wp.float64),first:wp.array(dtype=wp.int32),
             second:wp.array(dtype=wp.int32),limit:wp.float64,keep:wp.array2d(dtype=wp.int32)):
    k,q = wp.tid()
    i,j = first[q],second[q]
    offset = pose[k,i,0]-pose[k,j,0]
    bound = radius[i]+radius[j]+limit
    if wp.dot(offset,offset)>bound*bound:
        keep[k,q] = 0
        return
    # Only the face normals. Never cull on an approximate cross axis.
    for a in range(3):
        axis = pose[k,i,a+1]
        if wp.abs(wp.dot(axis,offset))>size[i][a]+extent(axis,size[j],pose,k,j)+limit:
            keep[k,q] = 0
            return
        other = pose[k,j,a+1]
        if wp.abs(wp.dot(other,offset))>size[j][a]+extent(other,size[i],pose,k,i)+limit:
            keep[k,q] = 0
            return
    keep[k,q] = 1
