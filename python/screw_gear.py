"""Shared screw-surface construction for sampled repeating gear profiles."""
import math

from gear_math import worm_section_controls, worm_spline_knots
from smooth_spline import interpolate


def tooth_curves(points, teeth):
    count, rem = divmod(len(points)-1, teeth)
    if rem:
        raise ValueError('Profile does not have a repeating tooth cell')
    cell = points[:count+1]
    cuts = [0]
    for i in range(1,len(cell)-1):
        a = complex(*cell[i])-complex(*cell[i-1])
        b = complex(*cell[i+1])-complex(*cell[i])
        if abs(a)<1e-10 or abs(b)<1e-10 or (a.real*b.real+a.imag*b.imag)/(abs(a)*abs(b)) < math.cos(math.radians(15)):
            cuts.append(i)
    cuts.append(len(cell)-1)
    curves=[]
    for lo,hi in zip(cuts,cuts[1:]):
        values=[complex(*p) for p in cell[lo:hi+1]]
        if hi-lo==1:
            if abs(values[-1]-values[0])>1e-10:
                curves.append(dict(degree=1,controls=values,knots=[0,0,1,1],samples=values))
            continue
        parameters=[0]
        for a,b in zip(values,values[1:]):
            parameters.append(parameters[-1]+abs(b-a))
        parameters=[t/parameters[-1] for t in parameters]
        d0=(values[1]-values[0])/parameters[1]
        d1=(values[-1]-values[-2])/(1-parameters[-2])
        curves.append(interpolate(values,parameters,d0,d1))
    return curves


def screw_surfaces(points, teeth, height, twist, double_helix=False, z_sign=1, curves=None):
    if curves is None:
        curves=tooth_curves(points,teeth)
    radius=max(abs(p) for c in curves for p in c['controls'])
    halves=2 if double_helix else 1
    surfaces=[]
    for half in range(halves):
        span=twist if not double_helix else (1 if half==0 else -1)*twist/2
        start=0 if half==0 else twist/2
        steps=max(1,math.ceil(abs(span)*(radius/(384*0.0005))**0.25))
        if steps>1000:
            raise ValueError('Helical gear has too many turns')
        rotation=worm_section_controls(1,1,start,span,steps)
        for curve in curves:
            grid=[[( (cp*r).real, (cp*r).imag,z_sign*height*(half+j/(3*steps))/halves)
                   for j,r in enumerate(rotation)] for cp in curve['controls']]
            surfaces.append(dict(grid=grid,curve=curve,half=half,halves=halves,span=span,start=start,
                                 v_knots=worm_spline_knots(steps)))
    return surfaces


def spline_value(control,knots,t,degree=3):
    n=len(control)-1
    k=n if t==1 else next(i for i in range(degree,n+1) if knots[i]<=t<knots[i+1])
    d=[list(control[j]) for j in range(k-degree,k+1)]
    for r in range(1,degree+1):
        for j in range(degree,r-1,-1):
            lo=knots[j+k-degree];hi=knots[j+1+k-r]
            a=(t-lo)/(hi-lo)
            d[j]=[(1-a)*x+a*y for x,y in zip(d[j-1],d[j])]
    return d[degree]
