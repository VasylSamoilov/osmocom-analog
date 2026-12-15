#!/usr/bin/env python3
# Python copy of osmocom frame.c block decode; tries scrambling on/off and bit offsets after the header.
import sys
H=[0xEC,0xD3,0xBA,0x75]  # H3,H2,H1,H0
def par(d): return sum(((bin(d&h).count('1')&1)<<(3-i)) for i,h in enumerate(H))
COL=[sum((((h>>b)&1)<<(3-i)) for i,h in enumerate(H)) for b in range(7,-1,-1)]+[8,4,2,1]
def fec(c):
    d=(c>>4)&0xff; s=par(d)^(c&15)
    if s==0: return d,0
    if s in COL: c^=1<<(11-COL.index(s)); return (c>>4)&0xff,1
    return d,2
def scr(n):
    sr=0x1E; out=[]
    for _ in range(n):
        o=(sr&1)^((sr>>4)&1); sr>>=1; sr|=o<<8; out.append(o)
    return out
SR0,CR0,POLY=None,None,0x0811
def crc(data,sr0,cr0):
    sr,cr=sr0,cr0
    for byte in data:
        for j in range(8):
            if (byte>>j)&1: cr^=sr
            sr=((sr<<1)^POLY)&0xffff if sr&0x8000 else (sr<<1)&0xffff
    return cr
def block(bits,s):
    b=[x^y for x,y in zip(bits,s)]
    cws=[int(''.join(str(b[j*20+i]) for j in range(12)),2) for i in range(20)]
    out=[fec(c) for c in cws]
    data=[o[0] for o in out]; err=sum(o[1] for o in out)
    return data,err
srinit,crinit=int(sys.argv[1],16),int(sys.argv[2],16)
for fn in sys.argv[3:]:
    s=open(fn).read().strip(); bits=[int(c) for c in s]
    best=None
    for off in range(-4,5):
        for sc in (1,0):
            st=24+off
            if st<0 or st+240>len(bits): continue
            sq=scr(240) if sc else [0]*240
            data,err=block(bits[st:st+240],sq)
            ok=crc(data[:18],srinit,crinit)==((data[18]<<8)|data[19])
            if best is None or (ok,-err)>(best[0],-best[1]): best=(ok,err,off,sc,data)
    ok,err,off,sc,data=best
    print(fn,'crc',ok,'fecerr',err,'off',off,'scr',sc,' '.join('%02x'%x for x in data[:18]))
