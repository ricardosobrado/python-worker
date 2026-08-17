"""Distance-integrated physical CameraFrame construction."""
import math
from cameras.base import BaseCamera
from .policies import INTEGRATION_STEP_M, TARGET_ALTITUDE_OFFSET_M
from .smoothing import response_alpha, smooth_angle, smooth_longitude, smooth_value

class PhysicalCameraTrajectory:
    def __init__(self, route, policy, integration_step_m=INTEGRATION_STEP_M):
        if integration_step_m<=0: raise ValueError("integration_step_m must be positive")
        self.route,self.policy,self.integration_step_m=route,policy,float(integration_step_m); self.reset()
    def reset(self): self._previous_runner_distance_m=self._camera_lat=self._camera_lon=self._camera_altitude=self._bearing=None
    def build_frames(self, distances): self.reset(); return [self.advance_to(d) for d in distances]
    def advance_to(self,distance):
        d=min(max(float(distance),0.0),self.route.total_distance_m)
        if self._previous_runner_distance_m is None: self._set_desired(self._desired(d))
        elif d<self._previous_runner_distance_m: raise ValueError("runner distances must be monotonic")
        else:
            delta=d-self._previous_runner_distance_m; count=max(1,math.ceil(delta/self.integration_step_m)); step=delta/count
            for i in range(1,count+1): self._smooth(self._desired(self._previous_runner_distance_m+step*i),step)
        self._previous_runner_distance_m=d; return self._frame(d)
    def _desired(self,d):
        runner=self.route.point_at_distance(d); bearing=self.route.bearing_at_distance(d,self.policy.direction_window_m); lat,lon=BaseCamera.offset_point(runner.latitude,runner.longitude,(bearing+180)%360,self.policy.rear_offset_m)
        return lat,lon,runner.elevation+self.policy.height_m,bearing
    def _set_desired(self,v): self._camera_lat,self._camera_lon,self._camera_altitude,self._bearing=v
    def _smooth(self,v,step):
        lat,lon,alt,bearing=v; self._camera_lat=smooth_value(self._camera_lat,lat,response_alpha(step,self.policy.position_response_m)); self._camera_lon=smooth_longitude(self._camera_lon,lon,response_alpha(step,self.policy.position_response_m)); self._camera_altitude=smooth_value(self._camera_altitude,alt,response_alpha(step,self.policy.height_response_m)); self._bearing=smooth_angle(self._bearing,bearing,response_alpha(step,self.policy.bearing_response_m))
    def _frame(self,d):
        runner=self.route.point_at_distance(d); target=self.route.point_at_distance(d+self.policy.look_ahead_m)
        if self.policy.center_ratio is not None: ratio=self.policy.center_ratio
        else:
            turn=self.route.turn_strength_at_distance(d,self.policy.turn_window_m)
            if turn<=self.policy.turn_start_degrees: ratio=self.policy.straight_center_ratio
            elif turn>=self.policy.full_turn_degrees: ratio=self.policy.minimum_turn_center_ratio
            else: ratio=self.policy.straight_center_ratio+(turn-self.policy.turn_start_degrees)/(self.policy.full_turn_degrees-self.policy.turn_start_degrees)*(self.policy.minimum_turn_center_ratio-self.policy.straight_center_ratio)
        center=self.route.point_at_distance(d+self.policy.look_ahead_m*ratio); target_alt=target.elevation+TARGET_ALTITUDE_OFFSET_M; horizontal=BaseCamera.distance_between((self._camera_lat,self._camera_lon,0),(target.latitude,target.longitude,0))
        return {"camera_lat":self._camera_lat,"camera_lon":self._camera_lon,"camera_altitude":self._camera_altitude,"target_lat":target.latitude,"target_lon":target.longitude,"target_altitude":target_alt,"center_lat":center.latitude,"center_lon":center.longitude,"center_altitude":center.elevation,"runner_lat":runner.latitude,"runner_lon":runner.longitude,"runner_altitude":runner.elevation,"bearing":self._bearing,"physical_pitch":math.degrees(math.atan2(horizontal,self._camera_altitude-target_alt))}
