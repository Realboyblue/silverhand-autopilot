"""Offline only. Correlate driver identity and motion commands by observer sequence."""
import csv,json,sys
from pathlib import Path


def summarize(folder,clock):
    with (folder/'authority.csv').open() as f:
        active=[r for r in csv.reader(f) if len(r)>=8 and r[4]=='driver']
    if not active or len({tuple(r[1:4]) for r in active})!=1:
        raise ValueError('expected a single journey')
    if any(r[6]!='0' or r[5] not in ('street','suspended')
           or (r[5]=='street' and r[8:10]!=['jolt-hybrid','street']) for r in active):
        raise ValueError('unverified authority')
    if any(int(b[0])!=int(a[0])+1 for a,b in zip(active,active[1:])):
        raise ValueError('missing authority rows')
    deliveries=[]
    last=None
    with clock.open() as f:
        for line in f:
            v=line.split()
            if len(v)<5:continue
            if v[1]=='suspend':last=v
            if v[1]=='delivered':
                deliveries.append((int(v[2]),int(v[4]),last and int(last[2])))
                last=None
    seqs={int(r[0]) for r in active if r[5]=='suspended'}
    if any(n in seqs for n,_,_ in deliveries):
        raise ValueError('command from suspended sample')
    delays=[]
    for line in (folder/'timing.log').read_text().splitlines():
        v=line.split()
        if len(v)!=9 or not int(active[0][0])<=int(v[0])<=int(active[-1][0]):continue
        marks=list(map(float,v[2:-1]))
        delta=round(1000*(marks[4]-marks[3]),2)
        if delta>=85:delays.append([int(v[0]),delta])
    jumps=[]
    last=None
    for row in active:
        if row[5]!='street':continue
        if last and row[11]!=last[11]:
            before=int(last[0])
            after=int(row[0])
            resume=next((e for e in deliveries if e[0]>=after),None)
            if not resume or resume[2]!=before:
                raise ValueError('missing neutral fence')
            jumps.append(dict(before=before,resumed=after,first_delivery=resume[0],
                              elapsed_ms=round((float(row[7])-float(last[7]))*1000,2)))
        last=row
    return dict(street=len(active)-len(seqs),suspended=len(seqs),resets=jumps,
                post_scan_delays_ms=delays)


if __name__=='__main__':
    print(json.dumps(summarize(*map(Path,sys.argv[1:])),indent=2))
