"""Render a measured preview of the FreeCAD-generated meshes. Requires numpy, numba and Pillow."""
from pathlib import Path
import json
import math
import numpy as np
from numba import njit
from PIL import Image, ImageDraw, ImageFont, ImageFilter

ROOT=Path(__file__).resolve().parent
data=[]


def unit(a):
    return a/np.linalg.norm(a)

def camera(direction):
    n=unit(np.array(direction,dtype=float))
    right=unit(np.cross([0.,0.,1.],n))
    return np.array([right,-np.cross(n,right),n]).T

@njit
def raster(xy,faces,w,h):
    z=np.full((h,w),-1.e6,dtype=np.float32)
    idx=np.full((h,w),-1,dtype=np.int32)
    for t in range(len(faces)):
        i,j,k=faces[t]
        x,y,depth=xy[i]
        u,v,d=xy[j]-xy[i]
        a,b,c=xy[k]-xy[i]
        det=u*b-a*v
        if abs(det)<1.e-6:
            continue
        left=max(0,int(math.floor(x+min(0.,u,a))))
        top=max(0,int(math.floor(y+min(0.,v,b))))
        right=min(w,int(math.ceil(x+max(0.,u,a)))+1)
        bottom=min(h,int(math.ceil(y+max(0.,v,b)))+1)
        for py in range(top,bottom):
            for px in range(left,right):
                s=((px-x)*b-a*(py-y))/det
                r=((py-y)*u-v*(px-x))/det
                if s>=-1.e-6 and r>=-1.e-6 and s+r<=1.000001:
                    test=depth+s*d+r*c
                    if test>z[py,px]:
                        z[py,px]=test
                        idx[py,px]=t
    return z,idx

@njit
def shadows(result,z,light_depth,transform,offset,bias):
    h,w=z.shape
    for y in range(h):
        for x in range(w):
            d=z[y,x]
            if d<-1.e5: continue
            s=round(x*transform[0,0]+y*transform[1,0]+d*transform[2,0]+offset[0])
            t=round(x*transform[0,1]+y*transform[1,1]+d*transform[2,1]+offset[1])
            if 0<=s<light_depth.shape[1] and 0<=t<light_depth.shape[0]:
                l=x*transform[0,2]+y*transform[1,2]+d*transform[2,2]+offset[2]
                if light_depth[t,s]>l+bias:
                    result[y,x]+=1

@njit
def paint(z,idx,colors,mask,scale):
    h,w=z.shape
    out=np.zeros((h,w,4),dtype=np.uint8)
    offsets=[]
    for i in range(10):
        a=i*math.pi/5
        for l in (.25,.59,1.2,2.1,3.2):
            offsets.append((round(math.cos(a)*l*scale),round(math.sin(a)*l*scale),l*scale))
    for y in range(h):
        for x in range(w):
            t=idx[y,x]
            if t<0: continue
            ao=0.
            for dx,dy,r in offsets:
                if 0<=x+dx<w and 0<=y+dy<h:
                    dd=z[y+dy,x+dx]-z[y,x]
                    if .45*r<dd<5*scale: ao+=min(1.,dd/r-.45)
            coeff=(1.-.009*ao)*(1.-.34*mask[y,x])
            for k in range(3): out[y,x,k]=min(255.,colors[t,k]*coeff)
            out[y,x,3]=255
    return out

def view(w,h,direction,gaps,include=None,aa=2):
    vertices=[]
    faces=[]
    colors=[]
    count=0
    for part,color,v,f in data:
        if include is not None and part not in include: continue
        vertices.append(np.asarray(v)+[0,0,gaps.get(part,0)])
        faces.append(np.asarray(f,dtype=np.int32)+count)
        colors.extend([list(bytes.fromhex(color))]*len(f))
        count+=len(v)
    vertices=np.concatenate(vertices)
    faces=np.concatenate(faces)
    colors=np.array(colors,dtype=float)
    axes=camera(direction)
    vv=vertices@axes
    w,h=w*aa,h*aa
    dims=vv.max(0)-vv.min(0)
    scale=min((w-6)/dims[0],(h-6)/dims[1])
    shift=[w/2.,h/2.,0]-(vv.max(0)+vv.min(0))*.5*scale
    z,idx=raster(vv*scale+shift,faces,w,h)
    v=vertices[faces]
    normals=np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0])
    normals/=np.maximum(1.e-9,np.linalg.norm(normals,axis=1))[:,None]
    normals[normals@axes[:,2]<0]*=-1.
    lights=[[-.66,-.58,1.6],[-.4,-.44,1.2],[-.2,-.3,1.7],[-.8,-.22,1.5],
            [-.12,-.66,1.3],[-.18,-.22,1.28],[-.7,-.86,1.32],[-.4,-.6,1.45]]
    if direction[2]<0:
        lights=[[x,y,-z] for x,y,z in lights]
    occ=np.zeros(z.shape,dtype=np.float32)
    for L in lights:
        light_axes=camera(L)
        lp=vertices@light_axes
        s=13.
        delta=np.array([5.,5.,0.])-lp.min(0)*s
        projected=lp*s+delta
        lz,_=raster(projected,faces,int(projected[:,0].max()+10),int(projected[:,1].max()+10))
        mat=axes.T@light_axes*(s/scale)
        shadows(occ,z,lz,mat,delta-shift@mat,2.4)
    occ/=len(lights)
    key=unit(np.mean(lights,axis=0))
    rim=unit(np.array([.8,.57,.32]))
    glow=np.maximum(normals@key,0)
    edge=np.maximum(normals@rim,0)
    spec=np.maximum(normals@unit(key+axes[:,2]),0)**22
    color=colors*(.72+.39*glow+.15*edge)[:,None]+(6+14*spec+3*edge)[:,None]
    result=Image.fromarray(paint(z,idx,color,occ,scale))
    return result.resize((w//aa,h//aa),Image.Resampling.LANCZOS)
