"""Tank Challenge: collision against the simulator's stepped DEM/DSM.
Each cell is a solid column. Only positive-length visits along the open
flight segment count; a corner-only neighbor is not crossed.
"""
import numpy as np

CLEAR, GROUND, OBJECT = 0, 1, 2

def collisions(ter, sx, sz, eye, tx, tz, slope, speed, gravity):
    """First blocking column for each supplied simulation arc (1-D vectors).
    Normalized path time t traverses the horizontal segment from 0 to 1.
    Vertical height is concave, so its minimum in a column is at an end.
    """
    dx = np.asarray(tx, dtype=float)-sx
    dz = np.asarray(tz, dtype=float)-sz
    dist = np.hypot(dx,dz)
    rise = dist*slope
    fall = gravity*(dist**2)*(1+slope**2)/(2*speed**2)
    result = np.zeros(dx.shape,np.uint8)
    if not result.size:
        return result
    surface = getattr(ter,'surface',ter.h)
    def axis(start,origin,delta):
        u = (start-origin)/ter.c
        step = np.sign(delta).astype(np.int32)
        at = np.floor(u).astype(np.int32) - ((delta<0)&(u==np.floor(u))).astype(np.int32)
        inv = np.divide(ter.c,delta,out=np.zeros_like(delta),where=delta!=0)
        boundary = np.where(delta==0,np.inf,(at+(step>0)-u)*inv)
        return at,step,boundary,np.abs(inv)

    j,sj,xt,xstep = axis(sx,ter.ox,dx)
    i,si,zt,zstep = axis(sz,ter.oz,dz)
    ids = np.arange(len(dx))
    start = np.zeros_like(dx)
    height = np.full_like(dx,eye)
    eps = 1e-11
    for _ in range(ter.nx+ter.nz+2):
        if not len(ids):
            return result
        end = np.minimum(1.,np.minimum(xt,zt))
        h = eye+end*(rise-end*fall)
        floor = ter.h[i,j]
        top = np.maximum(floor,surface[i,j])
        # Contact exactly at t=0 or t=1 alone does not block a hit.
        entry = height + np.where(start==0,1e-8,-1e-9)
        leave = h + np.where(end>=1-eps,1e-8,-1e-9)
        minimum = np.minimum(entry,leave)
        ground = minimum<=floor
        stop = ground | (minimum<=top) | ter.b[i,j]
        result[ids[stop]] = np.where(ground[stop],GROUND,OBJECT)
        keep = np.flatnonzero(~stop & (end<1-eps))
        if not len(keep):
            return result
        ids = ids[keep]
        start,height = end[keep],h[keep]
        rise,fall = rise[keep],fall[keep]
        sj,si = sj[keep],si[keep]
        xt,zt,xstep,zstep = xt[keep],zt[keep],xstep[keep],zstep[keep]
        cross_x,cross_z = xt<=start+eps,zt<=start+eps
        j,i = j[keep]+sj*cross_x,i[keep]+si*cross_z
        xt += xstep*cross_x
        zt += zstep*cross_z
    raise RuntimeError("DSM traversal did not reach the end of a simulation segment")

