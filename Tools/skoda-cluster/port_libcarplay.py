# Copyright 2026 lurii
"""Retarget the prebuilt CarPlay receiver library to the Skoda libAirPlay / libCoreUtils builds.

The library only arms itself when both files match a pinned SHA-256 and 18 code footprints of libAirPlay match.
R9890L (1989): code identical to the pinned build, only the hashes differ.
R9410L (1941): everything after 0x109f8 sits 0x58 lower (one unrelated function is shorter).
The optional phone-list pins (iAP2) are left alone: that feature stays off.
"""
import hashlib,re,struct,sys
VW_AIRPLAY=b'17f1a429b6a3d28b4d56115211300dc0eef747d9dde7ed431486bf38c01bd49d'
VW_CORE=b'a061db50c74c470db592a7d4d1bb0813d73db98c40a9b353ba51434d0e948226'
TABLE=0x2c38;COUNT=18;SHIFT_FROM=0x109f8
# file offset -> (register dst, register src, expected low-12 immediate)
ADDS={0xa5cc:(10,10,0x470),0xa780:(9,9,0x090),0xa788:(8,8,0xd7c)}
SOURCE='33a6a0e13678232f5196c9dded0b73b79617c41d04fd99240097731206ee1b94'
def add(rd,rn,imm):return struct.pack('<I',0x91000000|imm<<10|rn<<5|rd)
def port(lib,airplay,core,shift):
    assert hashlib.sha256(lib).hexdigest()==SOURCE
    d=bytearray(lib)
    for old,new in ((VW_AIRPLAY,airplay),(VW_CORE,core)):
        assert d.count(old)==1
        i=d.index(old);d[i:i+64]=hashlib.sha256(new).hexdigest().encode()
    for off,(rd,rn,imm) in ADDS.items():
        assert bytes(d[off:off+4])==add(rd,rn,imm),hex(off)
        assert 0<=imm-shift<4096
        d[off:off+4]=add(rd,rn,imm-shift)
    for i in range(COUNT):
        p=TABLE+i*20;off=struct.unpack_from('<I',d,p)[0]
        n=off-shift if off>=SHIFT_FROM else off
        want=bytes(d[p+4:p+20]);got=airplay[n:n+16]
        # same instructions; only pc-relative / page-low operands may move
        for a,b in zip(struct.unpack('<4I',want),struct.unpack('<4I',got)):
            def cls(x):
                if x&0x7c000000==0x14000000:return x&0xfc000000        # b / bl
                if x&0x1f000000==0x10000000:return x&0x9f00001f        # adr / adrp
                return x
            if cls(a)!=cls(b):
                assert a&0xffc003ff==b&0xffc003ff and a&0x7f800000 in(0x11000000,0x39000000),('footprint',i,hex(off),hex(a),hex(b))
        struct.pack_into('<I',d,p,n);d[p+4:p+20]=got
    return bytes(d)
if __name__=='__main__':
    lib,air,core,shift,out=sys.argv[1:]
    r=port(open(lib,'rb').read(),open(air,'rb').read(),open(core,'rb').read(),int(shift,0))
    open(out,'wb').write(r);print(out,hashlib.sha256(r).hexdigest())
