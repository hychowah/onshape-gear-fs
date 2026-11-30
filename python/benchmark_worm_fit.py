"""Compare local wheel fitting against a committed baseline, not CAD timing.

Run from any directory: python3 python/benchmark_worm_fit.py --repeat 5
Requires this repository's Git history. No extra Python packages are needed.
"""
import argparse
from bisect import bisect_right
import gc
import json
import math
from pathlib import Path
import statistics
import subprocess
import time
import types

import worm_envelope as current


def count_evaluations(module, params):
    class Counted(module.WheelSpaceCutter):
        full_values = 0
        direct_solves = 0

        def direct_angles(self, *args):
            self.direct_solves += 1
            return super().direct_angles(*args)

        def angular_value(self, *args):
            self.full_values += 1
            return super().angular_value(*args)
    model = Counted(**params)
    run_fit(module, model)
    return model.full_values, model.direct_solves


def run_fit(module, model):
    start = time.perf_counter()
    result = module.fit_space_cutter(model)
    elapsed = time.perf_counter() - start
    # Cached methods retain instances. Clear only after timing and keep each
    # trial cold; fitting includes all cache population costs.
    model.angles.cache_clear()
    model.point.cache_clear()
    if hasattr(model, 'contact_section'):
        model.contact_section.cache_clear()
    return result, elapsed


def surface_nodes(result):
    grids, nodes, _ = result
    if isinstance(nodes, int):
        uniform = [i/nodes for i in range(nodes+1)]
        return [(uniform,uniform) for _ in grids]
    us, vs = nodes
    if isinstance(us[0], list):
        return [(part_us,vs) for part_us in us]
    return [(us,vs) for _ in grids]


def sample_surface(grid, nodes, u, v):
    us,vs = nodes
    i = min(bisect_right(us,u)-1,len(us)-2)
    j = min(bisect_right(vs,v)-1,len(vs)-2)
    return current.bezier_patch(grid,i,j,(u-us[i])/(us[i+1]-us[i]),
                                (v-vs[j])/(vs[j+1]-vs[j]))


def compare_surfaces(old, new):
    worst = 0
    for g0,g1,n0,n1 in zip(old[0],new[0],surface_nodes(old),surface_nodes(new)):
        us = sorted(set(n0[0]).union(n1[0]))
        vs = sorted(set(n0[1]).union(n1[1]))
        for u0,u1 in zip(us,us[1:]):
            for v0,v1 in zip(vs,vs[1:]):
                for fu,fv in ((0,0),(.37,.61),(1,1)):
                    u,v = u0+fu*(u1-u0),v0+fv*(v1-v0)
                    worst = max(worst,math.dist(sample_surface(g0,n0,u,v),
                                                sample_surface(g1,n1,u,v)))
    return worst


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', default='HEAD')
    parser.add_argument('--repeat', type=int, default=5)
    parser.add_argument('--case', choices=('legacy', 'default', 'curved', 'fine', 'shifted', 'three-start'), default='legacy')
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('--repeat must be positive')
    root = Path(__file__).resolve().parents[1]
    source = subprocess.run(['git', 'show', f'{args.baseline}:python/worm_envelope.py'],
                            cwd=root, check=True, text=True, capture_output=True).stdout
    before = types.ModuleType('baseline_worm_envelope')
    exec(compile(source, f'{args.baseline}:python/worm_envelope.py', 'exec'), before.__dict__)
    diameter, _, _ = current.worm_set_size(.3, 1, 33, axis_distance=8)
    params = dict(module=.3, starts=1, teeth=33, diameter=diameter, face=5)
    if args.case != 'legacy':
        cases = {
            'default': (1,20,1,12,None,0,None),
            'curved': (.5,20,1,None,8,0,12),
            'fine': (.3,33,1,None,8,0,None),
            'shifted': (.57,18,1,None,8,-.14,None),
            'three-start': (1,20,3,12,None,0,None),
        }
        m,n,s,d,a,x,rim = cases[args.case]
        diameter,_,_ = current.worm_set_size(m,s,n,diameter=d,axis_distance=a,wheel_shift=x)
        params = dict(module=m,starts=s,teeth=n,diameter=diameter,face=5,
                      wheel_shift=x,standard=True,throated=True,rim_diameter=rim)
    results, times, calls, solves = {}, {'before': [], 'after': []}, {}, {}
    for trial in range(args.repeat):
        order = [('before', before), ('after', current)]
        if trial % 2:
            order.reverse()
        for label, module in order:
            gc.collect()
            results[label], elapsed = run_fit(module, module.WheelSpaceCutter(**params))
            times[label].append(elapsed)
    # Count in separate trials: wrapping angular_value penalizes the version
    # that calls it more often, distorting the timing comparison.
    for label, module in [('before', before), ('after', current)]:
        calls[label], solves[label] = count_evaluations(module, params)
    old, new = results['before'], results['after']
    if len(old[0]) != len(new[0]):
        raise RuntimeError('The number of cutter surfaces changed')
    report = dict(scope='Local Python fitting only; excludes FeatureScript and CAD kernel',
                  baseline=args.baseline, case=args.case, repeat=args.repeat, parameters=params,
                  median_seconds={k: statistics.median(v) for k, v in times.items()},
                  full_angular_evaluations=calls, direct_angle_solves=solves,
                  compact_control_points={k: sum((2*len(u))*(2*len(v)) for u,v in surface_nodes(r))
                                          for k,r in results.items()},
                  intervals_by_patch=[(len(u)-1,len(v)-1) for u,v in surface_nodes(new)],
                  sampled_fit_error_mm=new[2])
    if surface_nodes(old) == surface_nodes(new):
        report['max_control_point_difference_mm'] = max(
            math.dist(a,b) for ga,gb in zip(old[0],new[0])
            for ra,rb in zip(ga,gb) for a,b in zip(ra,rb))
    else:
        report['sampled_surface_difference_mm'] = compare_surfaces(old,new)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
