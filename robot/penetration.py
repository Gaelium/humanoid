"""An independent triangle–box intersection check at solver states.

For an overlap, report how far all six planes could be inset together
before losing contact. For a gap, report the negative uniform expansion
needed for overlap (L-infinity distance in the box frame).
"""
import warp as wp


@wp.func
def bound(a:wp.vec3,b:wp.vec3,c:wp.vec3,h:wp.vec3,n:wp.vec3):
    absolute=wp.abs(n)
    width=absolute[0]+absolute[1]+absolute[2]
    if width<1.0e-13:
        return float(10.)
    pa=wp.dot(a,n)
    pb=wp.dot(b,n)
    pc=wp.dot(c,n)
    high=wp.max(pa,wp.max(pb,pc))
    low=wp.min(pa,wp.min(pb,pc))
    return (wp.dot(h,absolute)-wp.max(-high,low))/width


@wp.func
def cross_axes(a:wp.vec3,b:wp.vec3,c:wp.vec3,h:wp.vec3,e:wp.vec3):
    d1=bound(a,b,c,h,wp.vec3(0.,e[2],-e[1]))
    d2=bound(a,b,c,h,wp.vec3(-e[2],0.,e[0]))
    d3=bound(a,b,c,h,wp.vec3(e[1],-e[0],0.))
    return wp.min(d1,wp.min(d2,d3))


@wp.func
def depth(a:wp.vec3,b:wp.vec3,c:wp.vec3,h:wp.vec3):
    # 3 box normals, 1 triangle normal, 9 edge cross products.
    lo=wp.min(a,wp.min(b,c))
    hi=wp.max(a,wp.max(b,c))
    v=wp.min(h,h-wp.max(lo,-hi))
    value=wp.min(v[0],wp.min(v[1],v[2]))
    value=wp.min(value,bound(a,b,c,h,wp.cross(b-a,c-a)))
    value=wp.min(value,cross_axes(a,b,c,h,b-a))
    value=wp.min(value,cross_axes(a,b,c,h,c-b))
    value=wp.min(value,cross_axes(a,b,c,h,a-c))
    return value


@wp.kernel
def measure(x:wp.array(dtype=wp.vec3),tri:wp.array(dtype=wp.vec3i),
            centers:wp.array(dtype=wp.vec3),half:wp.array(dtype=wp.vec3),
            result:wp.array(dtype=float)):
    i,j=wp.tid()
    t=tri[i]
    p=centers[j]
    value=depth(x[t[0]]-p,x[t[1]]-p,x[t[2]]-p,half[j])
    wp.atomic_max(result,j,value)


class Scan:
    def __init__(self,world):
        if not world.boxes:
            raise ValueError("Expected support boxes")
        self.world=world
        self.values=wp.full(len(world.boxes),-10.,dtype=float)

    def reset(self):
        self.values.fill_(-10.)

    def sample(self,x):
        w=self.world
        wp.launch(measure,(len(w.faces),len(w.boxes)),inputs=[x,w.faces,w.centers,w.half,self.values])

    def score(self,metrics,events):
        x=self.values.numpy().copy()*1000
        self.reset()
        self.sample(self.world.a.particle_q)
        final=self.values.numpy().copy()*1000
        metrics.update(face_inset_mm=x,final_inset_mm=final,deepest_mm=x.max())
        if x.max()>.50:
            events.append("face_penetration")
