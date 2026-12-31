# Copyright 2026 lurii
"""Retarget the two prebuilt video libraries to the Skoda cluster geometry.

decoder():  Android Auto decoder/surface library, 1920x1080 cut to 1920x720 -> 1280x720 cut to 1280x480.
carplay():  CarPlay receiver, asks the phone for a 1280x480 cluster picture instead of 1600x600, so that the
            stream can go to the cluster unchanged.
Every site is checked instruction by instruction before it is changed.
"""
import struct
def movz(rd,v,hw=0,sf=0):return (0xd2800000 if sf else 0x52800000)|hw<<21|v<<5|rd
def movk(rd,v,hw):return 0x72800000|hw<<21|v<<5|rd
def cmpw(rn,v):return 0x7100001f|v<<10|rn<<5
def cmpx(rn,v):return 0xf100001f|v<<10|rn<<5
def addi(rd,rn,v,sf=1,lsl12=0):return (0x91000000 if sf else 0x11000000)|lsl12<<22|v<<10|rn<<5|rd
def subi(rd,rn,v):return 0x51000000|v<<10|rn<<5|rd
DEC=[(0x134d8,cmpw(24,0x780),cmpw(24,0x500)),(0x134e4,cmpw(25,0x438),cmpw(25,0x2d0)),(0x1350c,cmpw(10,0x780),cmpw(10,0x500)),(0x1351c,cmpw(10,0x438),cmpw(10,0x2d0)),
 (0x13524,subi(10,24,0x780),subi(10,24,0x500)),(0x13534,subi(9,25,0x438),subi(9,25,0x2d0)),
 (0x13630,addi(8,8,0xb4),addi(8,8,0x78)),(0x1363c,addi(11,10,0x167),addi(11,10,0xef)),(0x13648,addi(10,10,0x780),addi(10,10,0x500)),(0x13668,cmpw(24,0x780),cmpw(24,0x500)),
 (0x13678,movz(2,0x1800),movz(2,0x6000)),(0x13680,movk(2,0x15,1),movk(2,9,1)),(0x13684,movz(27,0x1800),movz(27,0x6000)),(0x1368c,movk(27,0x15,1),movk(27,9,1)),
 (0x1369c,movz(2,0x8c00),movz(2,0xb000)),(0x136a4,movk(2,0xa,1),movk(2,4,1)),
 (0x136c8,movz(28,0x2d0),movz(28,0x1e0)),(0x136e0,movz(2,0x780),movz(2,0x500)),(0x136f8,addi(9,9,0x780),addi(9,9,0x500)),
 (0x13710,addi(9,21,0x151,1,1),addi(9,21,0x96,1,1)),(0x13714,movz(21,0x168),movz(21,0xf0)),(0x13718,addi(9,9,0x800),addi(9,9,0)),(0x13728,movz(2,0x780),movz(2,0x500)),(0x13740,addi(9,9,0x780),addi(9,9,0x500)),
 (0x14808,movz(4,0x780),movz(4,0x500)),(0x1480c,movz(5,0x2d0),movz(5,0x1e0)),(0x1483c,movz(9,0x1800),movz(9,0x6000)),(0x14848,movk(9,0x15,1),movk(9,9,1)),(0x1485c,movz(4,0x3c0),movz(4,0x280)),(0x14860,movz(5,0x168),movz(5,0xf0)),
 (0x15e18,movz(3,0x780),movz(3,0x500)),(0x15e1c,movz(4,0x2d0),movz(4,0x1e0)),(0x15ecc,movz(3,0x3c0),movz(3,0x280)),(0x15ed0,movz(4,0x168),movz(4,0xf0))]
W,H=0x640,0x258
CP=[(0x16834,cmpx(28,W),cmpx(28,1280)),(0x1683c,cmpx(29,H),cmpx(29,480)),
 # layout areas are stored for 1280x480 and scaled by 5/4: keep x4 before the common /4, and use unscaled columns
 (0x17220,movz(24,475),movz(24,380)),(0x1723c,movz(9,556),movz(9,445)),(0x17240,movz(10,563),movz(10,450)),(0x17248,movz(9,488),movz(9,390)),
 (0x17268,0x0b190b29,0x531e7729),(0x1728c,0x0b080908,0x531e7508),
 (0x17264,movz(3,W),movz(3,1280)),(0x1726c,movz(4,H),movz(4,480)),(0x175cc,movz(2,W),movz(2,1280)),(0x17618,movz(2,H),movz(2,480))]
CP+=[(a,cmpw(8,W),cmpw(8,1280)) for a in(0x1d300,0x1d338,0x1d354)]+[(a,cmpw(8,H),cmpw(8,480)) for a in(0x1d30c,0x1d344,0x1d360)]
def patch(d,sites):
    d=bytearray(d);pho,=struct.unpack_from('<Q',d,32);psz,pn=struct.unpack_from('<HH',d,54);seg=[struct.unpack_from('<IIQQQQ',d,pho+i*psz) for i in range(pn)]
    for va,old,new in sites:
        off=[va-v+o for t,f,o,v,_,sz in seg if t==1 and v<=va<v+sz];assert len(off)==1
        got,=struct.unpack_from('<I',d,off[0]);assert got==old,(hex(va),hex(got),hex(old));struct.pack_into('<I',d,off[0],new)
    return bytes(d)
def decoder(d):return patch(d,DEC)
def carplay(d):return patch(d,CP)
if __name__=='__main__':
    import sys;open(sys.argv[3],'wb').write({'decoder':decoder,'carplay':carplay}[sys.argv[1]](open(sys.argv[2],'rb').read()))
