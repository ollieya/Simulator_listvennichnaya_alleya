"""Single-lap route follower. Coordinates are simulation ground truth, SI units."""
import math,bisect

def clamp(x,a,b):return max(a,min(b,x))

def obstacle_distance(points,steering):
    k=math.tan(steering)/3.2;nearest=40.
    for x,y,z in points:
        if not all(map(math.isfinite,(x,y,z))) or not -2.35<z<-.18 or x<2.8:continue
        if abs(y-.5*k*x*x)<1.25:nearest=min(nearest,x-2.75)
    return nearest

class Pilot:
    def __init__(self,route):
        self.points=route['points'];self.spawn=route['spawn'];self.s=[0.]
        for a,b in zip(self.points,self.points[1:]):self.s.append(self.s[-1]+math.hypot(b[0]-a[0],b[1]-a[1]))
        self.index=0;self.progress=0.;self.state='driving';self.wait_until=None;self.next_stop=0
        self.stops=[]
        # Match each physical passenger stop once in each travel direction.
        for stop in route['stops']:
            if stop.get('marker_only'):continue
            xy=stop['axis_xy'];candidates=[]
            for i,p in enumerate(self.points):
                if math.hypot(p[0]-xy[0],p[1]-xy[1])<2.2:candidates.append(i)
            groups=[]
            for i in candidates:
                if not groups or i>groups[-1][-1]+1:groups.append([])
                groups[-1].append(i)
            for group in groups:
                i=min(group,key=lambda j:math.dist(self.points[j],xy))
                if 8<self.s[i]<self.s[-1]-8:self.stops.append((self.s[i],stop['name']))
        self.stops.sort();self.error=0.

    def point(self,s):
        i=min(len(self.points)-2,max(0,bisect.bisect_right(self.s,s)-1))
        f=clamp((s-self.s[i])/(self.s[i+1]-self.s[i]),0,1)
        return tuple(a+(b-a)*f for a,b in zip(self.points[i],self.points[i+1]))

    def step(self,x,y,yaw,v,now):
        if self.state in ['finished','fault']:return 0.,0.
        best=None
        for i in range(max(0,self.index-4),min(len(self.points)-1,self.index+24)):
            a,b=self.points[i:i+2];dx=b[0]-a[0];dy=b[1]-a[1];l2=dx*dx+dy*dy
            f=clamp(((x-a[0])*dx+(y-a[1])*dy)/l2,0,1);d=math.hypot(x-a[0]-f*dx,y-a[1]-f*dy)
            if best is None or d<best[0]:best=(d,i,self.s[i]+f*math.sqrt(l2))
        self.error,self.index,s=best;self.progress=max(self.progress,s)
        if self.error>2.2:self.state='fault';return 0.,0.
        goal=self.stops[self.next_stop][0] if self.next_stop<len(self.stops) else self.s[-1]
        remaining=goal-self.progress
        if remaining<.25 and abs(v)<.07:
            if self.next_stop==len(self.stops):self.state='finished';return 0.,0.
            self.state='stop'
            if self.wait_until is None:self.wait_until=now+3.
            if now<self.wait_until:return 0.,0.
            self.next_stop+=1;self.wait_until=None;self.state='driving'
            goal=self.stops[self.next_stop][0] if self.next_stop<len(self.stops) else self.s[-1];remaining=goal-self.progress
        # Aim from the rear axle, while route samples describe the body centre.
        look=2.6+abs(v)*.5;tx,ty=self.point(self.progress+look)
        rx=x-1.6*math.cos(yaw);ry=y-1.6*math.sin(yaw)
        dx=tx-rx;dy=ty-ry;local_y=-dx*math.sin(yaw)+dy*math.cos(yaw)
        steering=clamp(math.atan2(6.4*local_y,dx*dx+dy*dy),-.47,.47)
        curve=abs(steering)
        speed=min(2.,max(.65,2.-curve*3),math.sqrt(max(0,2*.45*max(0,remaining-.12))))
        return speed,steering
