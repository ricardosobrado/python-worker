"""Continuous route geometry measured in physical metres."""
import bisect
from dataclasses import dataclass
from cameras.base import BaseCamera

@dataclass(frozen=True)
class RoutePoint:
    latitude: float; longitude: float; elevation: float; distance_m: float

class RoutePath:
    _DISTANCE_EPSILON_M = 1e-6
    def __init__(self, points):
        self._points = tuple((float(p[0]),float(p[1]),float(p[2])) for p in points)
        if not self._points: raise ValueError("RoutePath requires at least one route point")
        cumulative=[0.0]
        for a,b in zip(self._points,self._points[1:]): cumulative.append(cumulative[-1]+BaseCamera.distance_between(a,b))
        self._cumulative_distances=tuple(cumulative)
    @property
    def total_distance_m(self): return self._cumulative_distances[-1]
    def distance_at_index(self,index):
        if not 0<=index<len(self._points): raise IndexError("route point index is out of range")
        return self._cumulative_distances[index]
    @staticmethod
    def shortest_angle_difference(first,second): return (second-first+180.0)%360.0-180.0
    def _point(self,index,distance):
        lat,lon,elev=self._points[index]; return RoutePoint(lat,lon,elev,distance)
    def point_at_distance(self,distance_m):
        if distance_m<=0: return self._point(0,0.0)
        if distance_m>=self.total_distance_m: return self._point(len(self._points)-1,self.total_distance_m)
        d=float(distance_m); lo=bisect.bisect_right(self._cumulative_distances,d)-1; hi=lo+1
        while hi<len(self._points) and self._cumulative_distances[hi]-self._cumulative_distances[lo]<=self._DISTANCE_EPSILON_M: lo,hi=hi,hi+1
        if hi>=len(self._points): return self._point(len(self._points)-1,self.total_distance_m)
        a,b=self._cumulative_distances[lo],self._cumulative_distances[hi]; f=(d-a)/(b-a); p,q=self._points[lo],self._points[hi]
        lon=(p[1]+f*self.shortest_angle_difference(p[1],q[1])+180.0)%360.0-180.0
        return RoutePoint(p[0]+f*(q[0]-p[0]),lon,p[2]+f*(q[2]-p[2]),d)
    def bearing_at_distance(self,distance_m,window_m):
        if window_m<=0: raise ValueError("window_m must be positive")
        d=min(max(float(distance_m),0.0),self.total_distance_m); a=max(0.0,d-window_m); b=min(self.total_distance_m,d+window_m)
        if b-a<=self._DISTANCE_EPSILON_M: return 0.0
        p,q=self.point_at_distance(a),self.point_at_distance(b); return BaseCamera.bearing_between((p.latitude,p.longitude,p.elevation),(q.latitude,q.longitude,q.elevation))
    def turn_strength_at_distance(self,distance_m,window_m):
        if window_m<=0: raise ValueError("window_m must be positive")
        d=min(max(float(distance_m),0.0),self.total_distance_m)
        if d-window_m<0 or d+window_m>self.total_distance_m: return 0.0
        a,b,c=self.point_at_distance(d-window_m),self.point_at_distance(d),self.point_at_distance(d+window_m)
        incoming=BaseCamera.bearing_between((a.latitude,a.longitude,a.elevation),(b.latitude,b.longitude,b.elevation)); outgoing=BaseCamera.bearing_between((b.latitude,b.longitude,b.elevation),(c.latitude,c.longitude,c.elevation))
        return abs(self.shortest_angle_difference(incoming,outgoing))
