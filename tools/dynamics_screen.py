# SPDX-License-Identifier: MIT
"""Compare the same delayed Pilot in synthetic scenes. No hooks, game or inputs."""
import cmath
from concurrent.futures import ProcessPoolExecutor
import csv
import ctypes as c
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'independent'))
from sim import simulate
from path import Path as Road

class Hoon:
    def __init__(self,path,level):
        dll=self.dll=c.CDLL(str(Path(path).resolve(strict=True)))
        dll.svd_new.argtypes=[c.c_uint]
        dll.svd_new.restype=c.c_void_p
        dll.svd_delete.argtypes=[c.c_void_p]
        dll.svd_delete.restype=None
        dll.svd_step.argtypes=[c.c_void_p]+[c.c_float]*7+[c.c_int,c.POINTER(c.c_float)]
        self.frame=(c.c_float*3)()
        self.ctx=dll.svd_new(level)
        if not self.ctx:raise ValueError('invalid profile')
        self.vel=0j
        self.yaw=0.

    def close(self):
        if self.ctx:self.dll.svd_delete(self.ctx)
        self.ctx=None

    def __call__(self,f,dt,steer,gas,brake,hand):
        u=self.vel/f
        # The virtual pad is right-positive. Map the plugin deadzone once.
        x=max(0,min(1,(abs(steer)-.13)/.87))
        lock=(-1 if steer>0 else 1)*x*(.68+.32*x)
        if not self.dll.svd_step(self.ctx,u.real,u.imag,self.yaw,dt,lock,gas,brake,
                                 int(hand>.5),self.frame):
            raise ValueError('model envelope')
        ax,ay,tau=self.frame
        # Only the forces are shared. Planar chassis inertia, drag and flat
        # ground remain assumptions. No native contacts or damage model.
        self.vel+=dt*(f*complex(ax,ay)-.012*self.vel)
        self.yaw+=dt*tau/1.82
        return f*cmath.exp(1j*self.yaw*dt),self.vel

def trial(job):
    lib,mode,case,delay=job
    actors={'straight':[], 'block':[(37,0)], 'follow':[(28,3)],
            'pass':[(37,1),(81,1)],'corner':[]}[case]
    road=Road([0j,70+0j,86+5j,93+17j,93+88j],18) if case=='corner' else None
    plant=None if mode=='legacy' else Hoon(lib,['classic','street','sport'].index(mode))
    try:
        result,t,p,gap,peak=simulate(actors,delay=delay,road=road,plant=plant)
        return mode,case,delay,result,round(t,3),round(gap,3) if actors else '',round(peak,2)
    finally:
        if plant:plant.close()

if __name__=='__main__':
    suite=[(sys.argv[1],m,k,d) for m in ('legacy','classic','street','sport')
           for k in ('straight','block','follow','pass','corner') for d in (.20,.27,.33)]
    writer=csv.writer(sys.stdout)
    writer.writerow('model scenario delay_s outcome elapsed_s minimum_box_gap_m peak_m_s'.split())
    with ProcessPoolExecutor(6) as pool:writer.writerows(pool.map(trial,suite))
