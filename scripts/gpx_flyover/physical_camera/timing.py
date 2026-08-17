"""Deterministic route-distance allocation for fixed output frame counts."""
import bisect
from cameras.base import BaseCamera
from .policies import DEFAULT_CURVATURE_WEIGHT

def uniform_distances(total_distance_m, sample_count):
    if sample_count<1: raise ValueError("sample_count must be positive")
    return [0.0] if sample_count==1 else [total_distance_m*i/(sample_count-1) for i in range(sample_count)]
def _delta(a,b): return abs((b-a+180.0)%360.0-180.0)
def _view(frame): return BaseCamera.bearing_between((frame["camera_lat"],frame["camera_lon"],0),(frame["target_lat"],frame["target_lon"],0))
def curvature_aware_distances(distances,frames,sample_count,curvature_weight=DEFAULT_CURVATURE_WEIGHT):
    if len(distances)!=len(frames) or not distances: raise ValueError("distances and frames must be non-empty and aligned")
    if sample_count<1 or curvature_weight<0: raise ValueError("invalid timing request")
    costs=[0.0]
    for i in range(1,len(frames)): costs.append(costs[-1]+(distances[i]-distances[i-1])+curvature_weight*_delta(_view(frames[i-1]),_view(frames[i])))
    result=[]
    for n in range(sample_count):
        target=costs[-1]*n/(sample_count-1) if sample_count>1 else 0.0; i=bisect.bisect_right(costs,target)-1
        if i<0: result.append(distances[0])
        elif i>=len(costs)-1: result.append(distances[-1])
        else:
            f=(target-costs[i])/(costs[i+1]-costs[i]); result.append(distances[i]+f*(distances[i+1]-distances[i]))
    if any(b<a for a,b in zip(result,result[1:])): raise RuntimeError("timing moved backwards")
    return result
