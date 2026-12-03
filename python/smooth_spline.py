"""Clamped C2 cubic interpolation with simple interior knots."""
import cmath

from spur_profile import spur_cell, equation


def basis(knots, t, degree=3):
    count=len(knots)-degree-1
    if t == 1:
        return [0]*(count-1)+[1]
    values=[float(a <= t < b) for a,b in zip(knots,knots[1:])]
    for d in range(1,degree+1):
        nxt=[]
        for i in range(len(values)-1):
            a=knots[i+d]-knots[i]
            b=knots[i+d+1]-knots[i+1]
            nxt.append(((t-knots[i])*values[i]/a if a else 0)+
                       ((knots[i+d+1]-t)*values[i+1]/b if b else 0))
        values=nxt
    return values


def interpolate(points, parameters, d0, d1):
    knots=[0]*4+list(parameters[1:-1])+[1]*4
    count=len(points)+2
    rows=[]; rhs=[]
    known={0:points[0],1:points[0]+d0*parameters[1]/3,
           count-2:points[-1]-d1*(1-parameters[-2])/3,count-1:points[-1]}
    for j in range(count):
        if j in known:
            row=[0]*count;row[j]=1
            rows.append(row);rhs.append(known[j])
        else:
            rows.append(basis(knots,parameters[j-1]));rhs.append(points[j-1])
    for k in range(count):
        pivot=max(range(k,count),key=lambda i:abs(rows[i][k]))
        rows[k],rows[pivot]=rows[pivot],rows[k]
        rhs[k],rhs[pivot]=rhs[pivot],rhs[k]
        d=rows[k][k]
        if abs(d)<1e-12:
            raise ValueError('Singular smooth tooth interpolation')
        rows[k]=[v/d for v in rows[k]];rhs[k]/=d
        for i in range(k+1,count):
            factor=rows[i][k]
            if factor:
                rows[i]=[a-factor*b for a,b in zip(rows[i],rows[k])]
                rhs[i]-=factor*rhs[k]
    cp=[0j]*count
    for i in reversed(range(count)):
        cp[i]=rhs[i]-sum(rows[i][j]*cp[j] for j in range(i+1,count))
    return dict(degree=3,controls=cp,knots=knots,samples=points,parameters=parameters,
                start_derivative=d0,end_derivative=d1)


def value(curve,t):
    return sum(p*b for p,b in zip(curve['controls'],basis(curve['knots'],t,curve['degree'])))


def analytic(spec,t):
    if spec['kind']=='arc':
        p=spec['radius']*cmath.exp(1j*(spec['start']+spec['span']*t))
        return spec.get('center', 0j)+p,1j*spec['span']*p
    span=spec['end']-spec['start']
    p,d=equation(spec['equation'],spec['start']+span*t)
    d*=span
    if spec.get('mirror'):
        p,d=p.conjugate(),d.conjugate()
    return p,d


def fit_equation(equation, parameters, tolerance):
    for _ in range(9):
        points=[equation(t)[0] for t in parameters]
        c=interpolate(points,parameters,equation(0)[1],equation(1)[1])
        refined=[0]
        for a,b in zip(parameters,parameters[1:]):
            error=max(abs(value(c,a+(b-a)*f)-equation(a+(b-a)*f)[0])
                      for f in (.125,.25,.375,.5,.625,.75,.875))
            if error>tolerance/2:
                refined.append((a+b)/2)
            refined.append(b)
        if len(refined)==len(parameters):
            return c
        parameters=refined
        if len(parameters)>256:
            break
    raise ValueError('Smooth tooth curve exceeds fitting tolerance')


def fit_analytic(spec,parameters,tolerance):
    curve = fit_equation(lambda t: analytic(spec, t), parameters, tolerance)
    curve['equation'] = spec
    return curve


def involute_curves(**params):
    cell,_,tolerance=spur_cell(**params)
    curves=[];i=0
    while i<len(cell):
        c=cell[i]
        if c['kind']=='line':
            curves.append(dict(degree=1,controls=c['controls'],knots=[0,0,1,1]))
            i+=1
        elif c['kind']=='arc':
            curves.append(fit_analytic(c,[0,1],tolerance));i+=1
        else:
            j=i+1
            while j<len(cell) and cell[j].get('equation')==c['equation'] and cell[j].get('mirror',False)==c.get('mirror',False):
                j+=1
            spec=dict(c,end=cell[j-1]['end'])
            ts=[0]+[(p['end']-spec['start'])/(spec['end']-spec['start']) for p in cell[i:j]]
            ts[-1]=1
            curves.append(fit_analytic(spec,ts,tolerance));i=j
    return curves
