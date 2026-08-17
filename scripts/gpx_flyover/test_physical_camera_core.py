#!/usr/bin/env python3
"""Fast deterministic regression tests for the extracted physical core."""
import math
from cameras.base import BaseCamera
from physical_camera import RoutePath, PhysicalCameraTrajectory, CHASE_POLICY, WIDE_POLICY, uniform_distances, curvature_aware_distances
from physical_camera.smoothing import response_alpha, smooth_angle

def route():
    lat,lon=41.1,-8.6; points=[(lat,lon,100.0)]
    for i in range(1,401):
        bearing=0 if i<200 else 90
        lat,lon=BaseCamera.offset_point(lat,lon,bearing,1); points.append((lat,lon,100+i*.1))
    return RoutePath(points)

def main():
    path=route(); assert path.point_at_distance(-1).distance_m==0 and path.point_at_distance(1e9).distance_m==path.total_distance_m
    assert response_alpha(0,10)==0 and 0<response_alpha(10,10)<1
    assert abs(smooth_angle(359,1,.5)-0)<1e-9
    dateline=RoutePath([(0,179.9,0),(0,-179.9,0)]); assert abs(abs(dateline.point_at_distance(dateline.total_distance_m/2).longitude)-180)<.2
    duplicate=RoutePath([(0,0,0),(0,0,1),(0,.001,2)]); assert math.isfinite(duplicate.point_at_distance(.01).latitude)
    dense=uniform_distances(path.total_distance_m,401)
    for policy in (CHASE_POLICY,WIDE_POLICY):
        frames=PhysicalCameraTrajectory(path,policy).build_frames(dense)
        assert len(frames)==401 and all(math.isfinite(v) for f in frames for v in f.values())
        frame=frames[100]; assert frame["target_altitude"]==frame["target_altitude"] and frame["physical_pitch"]>0
    frames=PhysicalCameraTrajectory(path,CHASE_POLICY).build_frames(dense)
    uniform=uniform_distances(path.total_distance_m,60); weighted=curvature_aware_distances(dense,frames,60,5)
    assert len(weighted)==60 and weighted[0]==0 and weighted[-1]==path.total_distance_m and all(b>=a for a,b in zip(weighted,weighted[1:]))
    assert curvature_aware_distances(dense,frames,60,0)==uniform
    print("Physical camera core tests passed.")
if __name__=="__main__": main()
