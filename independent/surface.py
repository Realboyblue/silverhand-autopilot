"""Stationary, bounded survey of the approach around a GPS turn, metres in world XY."""
import heapq
import math
import time
from drive import FRAME, state, read_frame, identity


def capture(s,road,name,lower=False):
    if s.planar>.12:
        raise ValueError("park for survey")
    pts=road.p[:125]
    # Match the observer's 80 m origin constraint. A downhill stop can
    # occur several metres before the requested survey station.
    for margin in (13,10,7,4):
        x,y=min(p.real for p in pts)-margin,min(p.imag for p in pts)-margin
        if math.hypot(x-s.x,y-s.y)<79:
            break
    else:
        raise ValueError("outside observer survey radius")
    w,h=max(p.real for p in pts)+13-x,max(p.imag for p in pts)+13-y
    step=max(.65,math.sqrt(w*h/9500))
    n,m=math.ceil(w/step),math.ceil(h/step)
    if n*m>10000 or step>1.5:
        raise ValueError("survey grid too large")
    z=(s.z+s.gz)*.5 if abs(s.z-s.gz)<10 else s.z
    if lower:
        z=max(s.z-6.9,s.gz-3)
    job=f'{time.time_ns()} {s.epoch} {x} {y} {z} {n} {m} {step}'
    root=FRAME.parent
    (root/'survey').write_text(job+'\n')
    for tick in range(450):
        time.sleep(.05)
        if tick%4==0:
            frame=read_frame()
            if frame:
                now=state(frame)
                if (identity(now)!=identity(s) or now.planar>.2 or
                        math.hypot(now.x-s.x,now.y-s.y)>.3):
                    raise ValueError("survey interrupted")
        if (root/'err').exists():
            raise ValueError((root/'err').read_text())
        if not (root/'surface').exists():
            continue
        rows=(root/'surface').read_text().splitlines()
        if len(rows)==n*m+2 and rows[0]==rows[-1]==job:
            after=state(read_frame())
            if identity(after)!=identity(s) or math.hypot(s.x-after.x,s.y-after.y)>.3:
                raise ValueError("stale survey")
            with open(name+'.surface','x') as out:
                out.write('\n'.join(rows)+'\n')
            layer=Surface(rows)
            if not lower and abs(s.gz-s.z)<9 and any(
                    layer.height(p)<-900 or layer.height(p)>s.gz+2.5
                    for centre in road.p[-45::2] for p in (centre,centre+2,centre-2,centre+2j,centre-2j)):
                lower_map=capture(s,road,name+'.lower',True)
                return layer.combine(rows,lower_map,s.gz)
            return layer
    raise ValueError("survey timeout")


class Surface:
    def __init__(self,rows):
        _,_,x,y,self.z,n,m,self.h=map(float,rows[0].split())
        self.o=complex(x,y)
        self.n,self.m=int(n),int(m)
        self.cells=[list(map(float,row.split())) for row in rows[1:-1]]
        if len(self.cells)!=self.n*self.m or rows[-1]!=rows[0]:
            raise ValueError("incomplete survey")
        self.blocked=set()
        self.posts=[]
        self.steps=set()
        for k,a in enumerate(self.cells):
            if len(a)<3:
                self.blocked.add(k)
                continue
            if len(a)>3:
                self.posts.append(complex(a[3],a[4]))
            for j,axis in ((k-1,1),(k-self.n,2)):
                if j<0 or axis==1 and k%self.n==0:
                    continue
                b=self.cells[j]
                if len(b)<3:
                    continue
                dz=a[0]-b[0]
                # Remove continuous local grade before testing the jump.
                residual=dz+self.h*(a[axis]+b[axis])*.5
                if abs(residual)>.115:
                    self.steps.add(k if dz>0 else j)
        self.blocked.update(self.steps)
        for p in self.posts:
            self.blocked.add(self.index(p))
        self.blocked.discard(-1)

    def index(self,p):
        a=(p-self.o)/self.h
        i,j=round(a.real),round(a.imag)
        return j*self.n+i if 0<=i<self.n and 0<=j<self.m else -1

    def point(self,k):
        return self.o+self.h*complex(k%self.n,k//self.n)

    def height(self,p):
        k=self.index(p)
        return self.cells[k][0] if k>=0 else -999

    def combine(self,rows,lower,z):
        # Where a canopy hides the destination deck, look below it.
        # Require explicit ground on that level and full headroom.
        if lower.o!=self.o or lower.h!=self.h or len(lower.cells)!=len(self.cells):
            raise ValueError("survey alignment")
        merged=rows[:]
        for i,(a,b) in enumerate(zip(self.cells,lower.cells)):
            if abs(b[0]+.42-z)<2 and (a[0]<-900 or a[0]-b[0]>2.6):
                merged[i+1]=' '.join(map(str,b))
        return Surface(merged)

    def distances(self,seeds):
        dist=[float('inf')]*len(self.cells)
        queue=[]
        for k in seeds:
            if k>=0 and dist[k]:
                dist[k]=0.
                heapq.heappush(queue,(0.,k))
        n=self.n
        while queue:
            d,k=heapq.heappop(queue)
            if d>dist[k]:
                continue
            for a,b in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)):
                j=k+a+b*n
                if not 0<=k%n+a<n or not 0<=j<len(dist):
                    continue
                cost=d+self.h*(1.4142 if a*b else 1)
                if cost<dist[j]:
                    dist[j]=cost
                    heapq.heappush(queue,(cost,j))
        return dist

    def build(self,road):
        self.clear=self.distances(self.blocked)
        self.offset=self.distances(self.index(p) for p in road.p)
        self.goal=road.goal

    def room(self,p):
        i=self.index(p)
        return self.clear[i] if i>=0 else 0.

    def width(self,p,f):
        # Three overlapping discs approximating the Hoon body.
        return min(self.room(p-f*1.83),self.room(p),self.room(p+f*1.83))

    def approach(self,goal,minimum):
        # Optimistic 2D cost-to-go. Only connected, supported cells may
        # guide the subsequent search with steering constraints.
        target=self.index(goal)
        n=self.n
        dist=[float('inf')]*len(self.cells)
        if target<0:
            raise ValueError("outside survey")
        dist[target]=0
        queue=[(0,target)]
        while queue:
            d,k=heapq.heappop(queue)
            if d>dist[k]:
                continue
            for a,b in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)):
                j=k+a+b*n
                if not 0<=k%n+a<n or not 0<=j<len(dist):
                    continue
                if self.clear[j]<minimum or self.offset[j]>15:
                    continue
                penalty=max(0,3.25-self.clear[j])**2*.32+.018*self.offset[j]
                cost=d+self.h*(1.4142 if a*b else 1)*(1+penalty)
                if cost<dist[j]:
                    dist[j]=cost
                    heapq.heappush(queue,(cost,j))
        return dist

    def detour(self,road,start,heading):
        """Search forward arcs on the observed level and connect to the original pin."""
        from cmath import exp,phase
        from path import Path
        self.build(road)
        minimum=1.5
        cost=self.approach(road.goal,minimum)
        if not math.isfinite(cost[self.index(start)]) or self.width(start,heading)<minimum:
            raise ValueError("no connected supported approach")
        # A state includes heading. Steering change is penalised and the
        # curvature bound is below the measured car's low-speed response.
        arcs=[]
        for turn in (0,-.055,.055,-.11,.11):
            arcs.append((turn,exp(3j*turn),[(t if not turn else (exp(1j*turn*t)-1)/(1j*turn),exp(1j*turn*t)) for t in (1,2,3)]))
        serial=0
        opened=[(0,0,serial,start,heading,0,[start])]
        visited=set()
        tried=0
        while opened and len(visited)<22000:
            _,g,_,p,f,last,path=heapq.heappop(opened)
            key=(self.index(p),round(phase(f)*10))
            if key in visited:
                continue
            visited.add(key)
            delta=(road.goal-p)/f
            if (0<delta.real<4.5 and abs(delta.imag)<1.15 and
                    abs(phase(f/road.f[-5]))<.65):
                curve=Path(path+[road.goal],11,sigma=2.3)
                tried+=1
                if tried>20:
                    break
                if max(map(abs,curve.k))>.14:
                    continue
                narrow=[a for a,(z,b) in enumerate(zip(curve.p,curve.f)) if self.width(z,b)<minimum]
                if not narrow:
                    return curve
                if narrow[-1]-narrow[0]>10:
                    continue
                centre=(narrow[0]+narrow[-1])*.5
                # Smoothing can cut the inside of a bend. Move the local
                # centreline with a quintic pulse, then recheck the body.
                from traffic import blend
                for offset in (.5,-.5,.85,-.85,1.2,-1.2):
                    pulse=[z+1j*curve.f[a]*offset*blend(1-abs(a-centre)/14)
                           for a,z in enumerate(curve.p)]
                    pulse[-1]=road.goal
                    fixed=Path(pulse,10,sigma=1.2)
                    if (max(map(abs,fixed.k))<=.138 and
                            all(self.width(z,b)>=minimum for z,b in zip(fixed.p,fixed.f))):
                        return fixed
            for k,rot,arc in arcs:
                q=p+arc[-1][0]*f
                j=self.index(q)
                if j<0 or not math.isfinite(cost[j]):
                    continue
                room=min(self.width(p+f*d,f*y) for d,y in arc)
                if room<minimum:
                    continue
                price=g+3*(1+.018*self.offset[j]+.28*max(0,3.1-room)**2)+6*abs(k-last)
                serial+=1
                heapq.heappush(opened,(price+1.24*cost[j],price,serial,q,f*rot,k,path+[q]))
        raise ValueError("no feasible curvature and clearance")


def surveyed(s,road,name):
    tile=capture(s,road,name)
    path=tile.detour(road,complex(s.x,s.y),complex(s.fx,s.fy)/math.hypot(s.fx,s.fy))
    with open(name+'.route','x') as route:
        for z,f,k,limit in zip(path.p,path.f,path.k,path.limit):
            print(z.real,z.imag,k,limit,tile.width(z,f),file=route)
    return path,tile
