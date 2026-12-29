"""Closed-loop ego vehicle with exogenous, recorded actor trajectories.

The recorded NPCs cannot react to a changed ego path. Use this for timing
diagnosis only. A missing track is unknown and cannot certify clearance.
"""
from bisect import bisect_left
from collections import defaultdict
from pathlib import Path
import argparse
import json
from rollout import run
from scenarios import Case,Body,Scene,Network,historical
from routes import link_merges


class Track:
    def __init__(self,points,kinds=()):
        self.times=[p[0] for p in points]
        self.data=points
        self.observed_kinds=tuple(kinds)

    def sample(self,t):
        j=bisect_left(self.times,t)
        if j<len(self.times) and self.times[j]==t:
            return self.data[j][1:]
        if j==0 or j==len(self.times):
            return None
        a,b=self.data[j-1],self.data[j]
        if b[0]-a[0]>.38 or abs(b[1]-a[1])>12:
            return None
        u=(t-a[0])/(b[0]-a[0])
        p,h,f,v=(x+u*(y-x) for x,y in zip(a[1:],b[1:]))
        return p,h,f/abs(f) if abs(f)>.4 else a[3],v


def load(folder,tag):
    start=float((folder/'logs'/(tag+'.start')).read_text().split()[3])
    groups=defaultdict(list)
    evidence=defaultdict(list)
    for line in (folder/'logs'/(tag+'.world')).read_text().splitlines():
        fields=line.split()
        if len(fields)<26 or fields[-3]!='gap' or (len(fields)-26)%10:
            raise ValueError('partial world')
        t=float(fields[1])-start
        for k in range(23,len(fields)-3,10):
            x,y,z,vx,vy,vz,fx,fy,kind=map(float,fields[k+1:k+10])
            f=complex(fx,fy)
            if abs(f)<.7:
                continue
            if kind not in (0,1,2,3,4,5):
                raise ValueError('unknown recorded actor kind')
            # Preserve exact observed classes for audit. Replay cannot
            # verify mounts between samples, so retain one pedestrian
            # track even across mounting and dismounting.
            key=fields[k],(0,1,2,1,0,2)[int(kind)]
            points=groups[key]
            if not points or t>points[-1][0]:
                points.append((t,complex(x,y),z,f/abs(f),complex(vx,vy)))
                evidence[key].append(int(kind))
    return [Body(key,0j,1,0,kind=kind,track=Track(points,evidence[key,kind]),visible=False,
                 half=.3 if kind==2 else 2.35,wide=.3 if kind==2 else .99)
            for (key,kind),points in groups.items() if len(points)>1]


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('tags',nargs='+')
    parser.add_argument('--mode',default='full')
    args=parser.parse_args()
    net=Network.load(args.folder/'lanes.json')
    net.add_changes()
    link_merges(net)
    scene=Scene(net)
    for tag in args.tags:
        s=historical(args.folder,tag)
        actors=load(args.folder,tag)
        for seed in range(3):
            print(json.dumps(run(Case(seed,tag,s,actors,scene),args.mode)),flush=True)
