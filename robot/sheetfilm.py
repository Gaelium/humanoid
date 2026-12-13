"""Offscreen cloth inspection. Render the actual triangles with the original topology."""

import numpy as np
from mujoco.egl import GLContext
from OpenGL import GL as gl
from OpenGL.GL import shaders

VERTEX="""#version 330 core
layout(location=0) in vec3 x;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 color;
layout(location=3) in vec3 pattern;
layout(location=4) in vec3 bary;
uniform mat4 camera;
uniform mat4 light;
out vec3 location;
out vec3 n;
out vec3 base;
out vec3 uv;
out vec3 edge;
out vec3 shadow;
void main(){
    gl_Position=camera*vec4(x,1.0);
    location=x;
    n=normal;
    base=color;
    uv=pattern;
    edge=bary;
    shadow=0.5+0.5*(light*vec4(x,1.0)).xyz;
}
"""

FRAGMENT="""#version 330 core
in vec3 location;
in vec3 n;
in vec3 base;
in vec3 uv;
in vec3 edge;
in vec3 shadow;
uniform sampler2D depths;
uniform vec3 sun;
uniform vec3 eye;
uniform float wires;
out vec4 fragment;
float visible(float ndotl){
    if (any(lessThan(shadow,vec3(0))) || any(greaterThan(shadow,vec3(1)))) return 1.0;
    vec2 texel=1.0/vec2(textureSize(depths,0));
    float compare=shadow.z-(0.00009+0.00038*(1.0-ndotl));
    float value=0.;
    for(int x=-2;x<=2;++x)
        for(int y=-2;y<=2;++y)
            value+=float(compare<=texture(depths,shadow.xy+vec2(x,y)*texel).r);
    return value/25.;
}
void main(){
    vec3 normal=normalize(n);
    if(dot(normal,eye)<0.0) normal=-normal;
    vec3 albedo=base;
    float key=max(0.0,dot(normal,sun));
    float lighting=visible(key);
    float edgeLight=0.08*pow(1.0-abs(dot(eye,normal)),3.0);
    if(uv.z>0.5){
        // A material-coordinate stripe and grid make stretching and inversion visible.
        if(!gl_FrontFacing) albedo=mix(albedo,vec3(0.34,0.59,0.81),0.7);
        vec2 r=abs(fract(uv.xy*10.-0.5)-0.5)/max(fwidth(uv.xy*10.),vec2(0.0001));
        float grid=1.-smoothstep(0.0,0.85,min(r.x,r.y));
        albedo=mix(albedo,vec3(0.92,0.99,0.92),0.23*grid);
        float stripe=1.0-smoothstep(0.002,0.003,abs(uv.x-0.011));
        albedo=mix(albedo,vec3(1.,0.62,0.22),stripe);
        vec3 d=smoothstep(vec3(0),fwidth(edge)*0.85,edge);
        albedo*=1.-wires*(1.-min(d.x,min(d.y,d.z)));
        edgeLight+=0.05*pow(max(0.,dot(normal,normalize(sun+eye))),12.);
    }
    float fill=.20+.12*(normal.z*.5+.5)+.09*max(0.,dot(normal,normalize(vec3(1.,1.,.4))));
    vec3 c=albedo*(fill+key*lighting*.84)+edgeLight*lighting;
    fragment=vec4(pow(clamp(c,0.,1.),vec3(1./2.2)),1.);
}
"""


WOOD=(.66,.52,.37)
TEXTILE=(.035,.46,.43)
PAD=(.13,.18,.22)
PIN=(.94,.33,.08)


def unit(a):
    return np.asarray(a)/np.linalg.norm(a)


def projection(target,direction,span,aspect=1.):
    """Parallel projection, span is vertical field of view in meters."""
    d=unit(direction)
    side=unit(np.cross([0.,0.,1.],d) if abs(d[2])<.9999 else [1.,0.,0.])
    up=np.cross(d,side)
    m=np.eye(4)
    m[:3,:3]=np.stack([side*2/(span*aspect),up*2/span,-d/3])
    m[:3,3]=-m[:3,:3]@target
    return m


def camera(target,az,alt,span):
    az,alt=np.deg2rad([az,alt])
    return target,[np.cos(alt)*np.cos(az),np.cos(alt)*np.sin(az),np.sin(alt)],span


def triangles(x,faces,color,uv=None):
    x=np.asarray(x,dtype=float)
    f=np.asarray(faces,dtype=int)
    pts=x[f]
    cross=np.cross(pts[:,1]-pts[:,0],pts[:,2]-pts[:,0])
    a=np.empty((len(f),3,15),np.float32)
    a[:,:,:3]=pts
    if uv is None:
        a[:,:,3:6]=(cross/np.maximum(1e-14,np.linalg.norm(cross,axis=1,keepdims=True)))[:,None]
        a[:,:,9:12]=0
    else:
        normals=np.zeros_like(x)
        for i in range(3):
            np.add.at(normals,f[:,i],cross)
        normals/=np.maximum(1.e-14,np.linalg.norm(normals,axis=1,keepdims=True))
        a[:,:,3:6]=normals[f]
        a[:,:,9:11]=uv[f,:2]
        a[:,:,11]=1
    a[:,:,6:9]=color
    a[:,:,12:]=np.eye(3)
    return a.reshape(-1,15)


def block(box,color=WOOD,rot=None):
    corners=np.array([[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],
                      [-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]])*box[3:]
    if rot is not None:
        corners=corners@rot.T
    f=[]
    for a,b,c,d in [(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]:
        f.extend([(a,b,c),(a,c,d)])
    return triangles(corners+box[:3],f,color)


def disk(r):
    v=[]
    f=[]
    for z in (0.,-.012):
        angle=np.linspace(0,2*np.pi,81)[:-1]
        v.extend(zip(r*np.cos(angle),r*np.sin(angle),np.full(len(angle),z)))
    for i in range(80):
        j=(i+1)%80
        f.extend([(160,i,j),(161,j+80,i+80),(i,i+80,j),(i+80,j+80,j)])
    v.extend([(0.,0.,0.),(0.,0.,-.012)])
    return triangles(v,f,WOOD)


class Studio:
    def __init__(self,recorder,world,scale=2):
        self.rec=recorder
        self.world=world
        self.scale=scale
        self.ctx=GLContext(2048,2048)
        self.ctx.make_current()
        self.rec.views.append(self)
        self.rec.renderer=gl.glGetString(gl.GL_RENDERER).decode()
        if world.c.get("device")=="cuda:0" and "NVIDIA" not in self.rec.renderer:
            raise RuntimeError("Expected NVIDIA EGL")
        self.fixed=[block(box) for box in world.boxes]
        self.sun=unit([-.65,-.5,1.2])
        self.program=shaders.compileProgram(shaders.compileShader(VERTEX,gl.GL_VERTEX_SHADER),
                                            shaders.compileShader(FRAGMENT,gl.GL_FRAGMENT_SHADER))
        self.depth=shaders.compileProgram(shaders.compileShader(VERTEX,gl.GL_VERTEX_SHADER),
                                         shaders.compileShader("#version 330 core\nvoid main(){}",gl.GL_FRAGMENT_SHADER))
        self.vao=gl.glGenVertexArrays(1)
        self.buf=gl.glGenBuffers(1)
        gl.glBindVertexArray(self.vao)
        gl.glBindBuffer(gl.GL_ARRAY_BUFFER,self.buf)
        for i in range(5):
            gl.glEnableVertexAttribArray(i)
            gl.glVertexAttribPointer(i,3,gl.GL_FLOAT,False,60,gl.ctypes.c_void_p(12*i))
        self.shadow=self.target(2048,2048,True)
        self.canvas=self.target(864*scale,544*scale,False)
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glDisable(gl.GL_CULL_FACE)
        gl.glPixelStorei(gl.GL_PACK_ALIGNMENT,1)

    @staticmethod
    def target(w,h,shadow):
        fb=gl.glGenFramebuffers(1)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER,fb)
        t=gl.glGenTextures(1)
        gl.glBindTexture(gl.GL_TEXTURE_2D,t)
        for d in (gl.GL_TEXTURE_MAG_FILTER,gl.GL_TEXTURE_MIN_FILTER):
            gl.glTexParameteri(gl.GL_TEXTURE_2D,d,gl.GL_NEAREST)
        gl.glTexImage2D(gl.GL_TEXTURE_2D,0,gl.GL_DEPTH_COMPONENT24,w,h,0,gl.GL_DEPTH_COMPONENT,gl.GL_FLOAT,None)
        gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER,gl.GL_DEPTH_ATTACHMENT,gl.GL_TEXTURE_2D,t,0)
        if shadow:
            gl.glDrawBuffer(gl.GL_NONE)
            gl.glReadBuffer(gl.GL_NONE)
        else:
            buf=gl.glGenRenderbuffers(1)
            gl.glBindRenderbuffer(gl.GL_RENDERBUFFER,buf)
            gl.glRenderbufferStorage(gl.GL_RENDERBUFFER,gl.GL_RGBA8,w,h)
            gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER,gl.GL_COLOR_ATTACHMENT0,gl.GL_RENDERBUFFER,buf)
        if gl.glCheckFramebufferStatus(gl.GL_FRAMEBUFFER)!=gl.GL_FRAMEBUFFER_COMPLETE:
            raise RuntimeError("Offscreen framebuffer incomplete")
        return fb,t

    def render(self,x,views,bodies=(),wires=.24):
        from PIL import Image
        self.ctx.make_current()
        mesh=self.world.sheet
        cloth=[]
        layers=self.world.c.get("layers",1)
        if "strata" in self.world.c:
            # The independent articles have different shapes and triangle counts.
            bound=np.cumsum([n for n,_,_ in self.world.c["strata"]])
            colors=[(.62,.21,.12),(.16,.30,.73),TEXTILE]
            owners=np.searchsorted(bound,mesh.triangles,side="right")
            if not np.all(owners==owners[:,0:1]) or len(bound)!=len(colors):
                raise ValueError("Invalid layered rendering groups")
            for j,color in enumerate(colors):
                group=mesh.triangles[owners[:,0]==j]
                cloth.append(triangles(x,group,color,mesh.vertices))
        else:
            for j,group in enumerate(np.split(mesh.triangles,layers)):
                color=TEXTILE if j+1==layers else (.75,.23,.17)
                cloth.append(triangles(x,group,color,mesh.vertices))
        data=np.concatenate([*self.fixed,*bodies,*cloth])
        if not np.isfinite(data).all():
            raise RuntimeError("Non-finite display geometry")
        gl.glBufferData(gl.GL_ARRAY_BUFFER,data.nbytes,data,gl.GL_STREAM_DRAW)
        light=projection(x.mean(axis=0),self.sun,1.25)
        def matrix(program,name,m):
            gl.glUniformMatrix4fv(gl.glGetUniformLocation(program,name),1,True,m.astype(np.float32))
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER,self.shadow[0])
        gl.glViewport(0,0,2048,2048)
        gl.glClear(gl.GL_DEPTH_BUFFER_BIT)
        gl.glUseProgram(self.depth)
        matrix(self.depth,"camera",light)
        gl.glDrawArrays(gl.GL_TRIANGLES,0,len(data))
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER,self.canvas[0])
        p=self.program
        gl.glUseProgram(p)
        gl.glActiveTexture(gl.GL_TEXTURE0)
        gl.glBindTexture(gl.GL_TEXTURE_2D,self.shadow[1])
        gl.glUniform1i(gl.glGetUniformLocation(p,"depths"),0)
        gl.glUniform3fv(gl.glGetUniformLocation(p,"sun"),1,self.sun.astype(np.float32))
        gl.glUniform1f(gl.glGetUniformLocation(p,"wires"),wires)
        matrix(p,"light",light)
        images=[]
        for (w,h),(point,direction,span) in zip([(864,544),(368,224)],views,strict=True):
            width,height=w*self.scale,h*self.scale
            gl.glViewport(0,0,width,height)
            gl.glClearColor(.13,.22,.27,1.)
            gl.glClear(gl.GL_COLOR_BUFFER_BIT|gl.GL_DEPTH_BUFFER_BIT)
            matrix(p,"camera",projection(point,direction,span,w/h))
            gl.glUniform3fv(gl.glGetUniformLocation(p,"eye"),1,unit(direction).astype(np.float32))
            gl.glDrawArrays(gl.GL_TRIANGLES,0,len(data))
            a=gl.glReadPixels(0,0,width,height,gl.GL_RGB,gl.GL_UNSIGNED_BYTE)
            img=Image.frombytes("RGB",(width,height),a).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
            images.append(np.asarray(img.resize((w,h),Image.Resampling.LANCZOS)))
        return images

    def close(self):
        self.ctx.free()
