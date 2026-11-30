"""Render the numerical three-start regression case; does not run Onshape."""
from pathlib import Path
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from worm_envelope import WormEnvelope


def render(destination):
    model=WormEnvelope(starts=3)
    fig=plt.figure(figsize=(10,8),facecolor='#edf2f5')
    ax=fig.add_subplot(projection='3d',facecolor='#edf2f5')
    for tooth in range(model.teeth):
        angle=-2*math.pi*tooth/model.teeth
        c,s=math.cos(angle),math.sin(angle)
        for part in range(6):
            points=np.array([[model.point(part,u,v) for v in np.linspace(0,1,9)] for u in np.linspace(0,1,13)])
            X,Y,Z=points[:,:,0],points[:,:,1],points[:,:,2]
            xx,yy=c*X-s*Y,s*X+c*Y
            ax.plot_surface(Z,yy-model.center,-xx,color='#6b9ebd',linewidth=0,edgecolor='none',antialiased=False,shade=True)
    for v in (0,1):
        boundary=[]
        for tooth in range(model.teeth):
            angle=-2*math.pi*tooth/model.teeth
            c,s=math.cos(angle),math.sin(angle)
            for part in range(6):
                for u in np.linspace(0,1,13,endpoint=False):
                    x,y,w=model.point(part,u,v)
                    boundary.append((w,s*x+c*y-model.center,-(c*x-s*y)))
        center=(model.face*(v-0.5),-model.center,0)
        triangles=[[center,boundary[i],boundary[(i+1)%len(boundary)]] for i in range(len(boundary))]
        ax.add_collection3d(Poly3DCollection(triangles,facecolor='#84aec8',edgecolor='none',antialiased=False))
    length=model.face+2*math.pi*model.module
    d=model.d
    angles=[0,d['flank'],d['half_pitch'],d['half_pitch']+d['flank'],2*d['half_pitch']]
    radii=[d['root'],d['tip'],d['tip'],d['root'],d['root']]
    for k in range(model.starts):
        for part in range(4):
            us=np.linspace(0,1,17)[:,None]
            zs=np.linspace(-length/2,length/2,151)[None,:]
            r=radii[part]+us*(radii[part+1]-radii[part])
            theta=model.phase+2*d['half_pitch']*k+angles[part]+us*(angles[part+1]-angles[part])+model.kappa*zs-math.pi/2
            ax.plot_surface(r*np.cos(theta),r*np.sin(theta),np.broadcast_to(zs,theta.shape),color='#d5a36b',linewidth=0,edgecolor='none',antialiased=False,shade=True)
    for z in (-length/2,length/2):
        boundary=[]
        for k in range(model.starts):
            for part in range(4):
                for u in np.linspace(0,1,17,endpoint=False):
                    r=radii[part]+u*(radii[part+1]-radii[part])
                    theta=model.phase+2*d['half_pitch']*k+angles[part]+u*(angles[part+1]-angles[part])+model.kappa*z-math.pi/2
                    boundary.append((r*math.cos(theta),r*math.sin(theta),z))
        triangles=[[(0,0,z),boundary[i],boundary[(i+1)%len(boundary)]] for i in range(len(boundary))]
        ax.add_collection3d(Poly3DCollection(triangles,facecolor='#ddb582',edgecolor='none',antialiased=False))
    ax.set_xlim(-7,7);ax.set_ylim(-29,8);ax.set_zlim(-12,12)
    ax.set_box_aspect((14,37,24),zoom=1.12);ax.view_init(elev=24,azim=-28);ax.set_proj_type('ortho')
    ax.set_axis_off()
    fig.suptitle('Three-start worm with generated wheel envelope',fontsize=15,y=0.96)
    fig.text(0.5,0.055,'Module 1 · 20 wheel teeth · worm pitch Ø12 mm · face 5 mm\nNumerical surface preview; Onshape regeneration is not validated.',ha='center',fontsize=10,color='#425466')
    fig.tight_layout()
    fig.savefig(destination,dpi=170,facecolor=fig.get_facecolor(),bbox_inches='tight')
    plt.close(fig)


if __name__=='__main__':
    render(Path(__file__).resolve().parents[1]/'docs/images/worm-set-3-start-preview.png')
