"""Camera-derived observation stations. Pure geometry; never actuates hardware.

Old target XY guides reacquisition only. Height is a conservative interval, not
a fabricated grasp Z. Real grasp planning must receive a new RGB-D observation.
"""
import math
import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class CameraView:
    def __init__(self, geometry):
        self.T = np.asarray(geometry['T_base_cam'], float)
        self.K = np.asarray(geometry['K'], float)
        self.width, self.height = map(int, geometry['size'])
        self.ground = float(geometry['ground_z'])
        self.heights = tuple(map(float, geometry['object_height_range']))
        if (not geometry.get('live_fk') or self.T.shape != (4,4) or self.K.shape != (4,)
                or not np.isfinite(self.T).all() or not np.isfinite(self.K).all()
                or not np.allclose(self.T[3], [0,0,0,1])
                or not np.allclose(self.T[:3,:3].T@self.T[:3,:3], np.eye(3), atol=1e-5)
                or abs(np.linalg.det(self.T[:3,:3])-1)>1e-5
                or min(self.K[:2])<=0 or min(self.width,self.height)<100
                or len(self.heights)!=2 or not all(map(math.isfinite, [self.ground,*self.heights]))
                or not 0<=self.heights[0]<self.heights[1]<=.4):
            raise ValueError('invalid live camera geometry')
        # Top/side margins; bottom 28% excluded for gripper/near-field clipping.
        self.bounds = (.12*self.width,.88*self.width,.12*self.height,.72*self.height)

    def pixel(self, body):
        p=self.T[:3,:3].T@(np.asarray(body,float)-self.T[:3,3])
        if p[2]<=.15 or not np.isfinite(p).all():return None
        fx,fy,cx,cy=self.K
        return (fx*p[0]/p[2]+cx,fy*p[1]/p[2]+cy,float(p[2]))

    def body_point(self, u_fraction=.5, v_fraction=.48):
        fx,fy,cx,cy=self.K
        ray=self.T[:3,:3]@np.array([(self.width*u_fraction-cx)/fx,(self.height*v_fraction-cy)/fy,1.])
        z=self.ground+(self.heights[0]+self.heights[1])/2
        if abs(ray[2])<1e-6:raise ValueError('camera ray parallel to ground')
        scale=(z-self.T[2,3])/ray[2]
        if scale<=0:raise ValueError('camera ray points away from ground')
        return self.T[:3,3]+scale*ray

    def visible(self, target, pose, margin_m=.08):
        dx,dy=target[0]-pose[0],target[1]-pose[1];c,s=math.cos(pose[2]),math.sin(pose[2])
        x,y=c*dx+s*dy,-s*dx+c*dy
        # Include target size, XY uncertainty and the entire configured height band.
        pixels=[self.pixel((x+ex,y+ey,self.ground+h)) for ex in (-margin_m,margin_m)
                for ey in (-margin_m,margin_m) for h in self.heights]
        lo,hi,top,bottom=self.bounds
        return all(p is not None and lo<=p[0]<=hi and top<=p[1]<=bottom and p[2]<=3. for p in pixels)

    def stations(self, target, pose, history=None, *, max_move=.8, excluded=()):
        bearing=math.atan2(target[1]-pose[1],target[0]-pose[0])
        options=[]
        if history is not None:options.append(('saved_view',tuple(history)))
        for yaw in (pose[2],bearing,bearing-math.radians(15),bearing+math.radians(15)):
            for v in (.48,.36,.58):
                for u in (.5,.4,.6):
                    b=self.body_point(u,v);c,s=math.cos(yaw),math.sin(yaw)
                    options.append(('camera_view',(target[0]-c*b[0]+s*b[1],target[1]-s*b[0]-c*b[1],wrap(yaw))))
        out=[]
        for kind,p in options:
            distance=math.hypot(p[0]-pose[0],p[1]-pose[1])
            if (not np.isfinite(p).all() or distance>max_move or not self.visible(target,p)
                    or any(math.hypot(p[0]-q[0],p[1]-q[1])<.10 and abs(wrap(p[2]-q[2]))<math.radians(8) for q in excluded)
                    or any(math.hypot(p[0]-q['pose'][0],p[1]-q['pose'][1])<.015 and abs(wrap(p[2]-q['pose'][2]))<.02 for q in out)):
                continue
            out.append(dict(kind=kind,pose=list(map(float,p)),distance=distance,
                cost=distance+.5*abs(wrap(p[2]-pose[2]))))
        return sorted(out,key=lambda q:(q['kind']!='saved_view',q['cost']))
