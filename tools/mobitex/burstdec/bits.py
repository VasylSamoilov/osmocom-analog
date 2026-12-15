#!/usr/bin/env python3
# cu8 burst -> hard bits after 0x3333+0xB433 sync (header 24 + 3 blocks), best sampling phase. Writes <name>.bits (one char per bit)
import sys, numpy as np
fs=1024000; sps=fs/8000
SYNC='00110011001100111011010000110011'
def demod(fn, off):
    d=np.fromfile(fn,dtype=np.uint8).astype(np.float32)-127.5; z=d[0::2]+1j*d[1::2]
    n=np.arange(len(z)); z=z*np.exp(-2j*np.pi*off*n/fs)
    h=np.sinc(np.arange(-256,257)*2*7000/fs)*np.hamming(513); h/=h.sum(); z=np.convolve(z,h,'same')
    f=np.angle(z[1:]*np.conj(z[:-1]))
    return np.convolve(f,np.ones(int(sps))/sps,'same')
for fn in sys.argv[1:]:
    best=None
    for off in (-600,-300,-900,0,-1200):
        f=demod(fn,off)
        for ph in np.arange(0,sps,4):
            pos=np.arange(ph,len(f)-1,sps).astype(int); v=f[pos]
            s=''.join('1' if x>0 else '0' for x in v)
            for inv in (0,1):
                t=s if not inv else s.translate(str.maketrans('01','10'))
                i=t.find(SYNC)
                if i<0: continue
                # eye quality: mean |v| over header+blocks
                q=np.mean(np.abs(v[i+32:i+32+24+720]))
                if best is None or q>best[0]: best=(q,off,ph,inv,t[i+32:i+32+24+720])
    if best is None: print(fn,'no sync'); continue
    q,off,ph,inv,bits=best
    open(fn.rsplit('/',1)[-1]+'.bits','w').write(bits)
    print(fn,'off',off,'phase',ph,'inv',inv,'q %.3f'%q,'bits',len(bits))
