# -*- coding: utf-8 -*-
# Copyright 2026 lurii
"""Wireless Android Auto / CarPlay where the factory country check leaves the access point without a 5 GHz channel.

wlanmgr keeps its settings in wlmib.conf.  The file has a factory switch, "disable_geo": with it wlanmgr takes the 5 GHz
channel from the car's coding, starts with country DE and does not follow the country any more.  Only this one byte is
ever written, in place, so owner, mode and labels of the file stay as they are.  The hotspot name and password in the same
file are neither logged nor copied.

With the switch on wlanmgr still takes the country from the car's own region code (0x0B49), and if that one has no 5 GHz
channel nothing is won.  So, for as long as the program runs, three of its instructions are changed in memory: the region
code is received but not applied, and DE stays.  The program file is not touched, a restart of the unit undoes it.
wlanmgr must never be stopped from here: its service is set up to reboot the unit when it ends.
"""
from __future__ import print_function
import hashlib,os,stat,struct,sys,time

CONF='/data/lge/wlan/wlmib.conf'
MARK='/data/smartlink-wifi-region'      # the switch was set by this package, not by the owner of the car
LOCK='/run/smartlink-wifi-region'
LOG='/data/smartlink-trace/wifi-region.log'
#        size  version      country  channel  switch
LAYOUTS={128:(b'191128\0',  115,     120,     125),      # MU1941
         132:(b'200331\0',  120,     124,     129)}      # MU1989

PROGRAM='/lge/app_rw/wlan/wlanmgr'
GROUP='/sys/fs/cgroup/systemd/system.slice/wlanmgr.service/cgroup.procs'
RET=b'\xc0\x03\x5f\xd6'
# program hash: (instructions: address, expected, new), region code, driver country, driver is up
CODE={
 'e20d948bc8aacbb2e538a68757469bf80883bab95dd621a483324f97c705c14b':((                 # MU1941
   (0xf2614,b'\xa1\xaf\xff\x17',RET),                    # region code received: do not set the country
   (0xf3b6c,b'\x61\x07\x00\x34',b'\x3b\x00\x00\x14'),     # start: always the built-in DE
   (0xf6678,b'\xff\xc3\x02\xd1',RET)),                   # country event: MU1989 ignores it by itself with the switch on
   0x20bc38+0x44f,0x22b170+140,0x22b170+508),
 'e987d3b00f98a29606309092bcc01074a1fb3456fdcece2a9c0e7728e45febcc':((                 # MU1989
   (0x14e984,b'\x33\x97\xff\x17',RET),
   (0x14fe64,b'\x21\x0c\x00\x34',b'\x61\x00\x00\x14')),
   0x282d18+0x3bf,0x2a21f8+140,0x2a21f8+508)}

class Unknown(Exception):pass

def log(text):
    try:
        if not os.path.isdir(os.path.dirname(LOG)):return
        full=os.path.exists(LOG) and os.stat(LOG).st_size>50000
        with open(LOG,'w' if full else 'a') as f:f.write('%s %s\n'%(time.strftime('%Y-%m-%d %H:%M:%S'),text))
    except (IOError,OSError):pass

def attach(writable=False):
    fd=os.open(CONF,(os.O_RDWR if writable else os.O_RDONLY)|os.O_NOFOLLOW|os.O_NONBLOCK)
    st=os.fstat(fd)
    if not stat.S_ISREG(st.st_mode) or st.st_nlink!=1:os.close(fd);raise Unknown('not a plain file')
    return fd

def parse(fd):
    os.lseek(fd,0,0);raw=os.read(fd,256);layout=LAYOUTS.get(len(raw))
    if layout is None or not raw.startswith(layout[0]):raise Unknown('unknown format, %d bytes'%len(raw))
    _,country,channel,switch=layout
    code=raw[country:country+2].decode('ascii','replace')
    return dict(country=code if code.isalpha() and code.isupper() else '',channel=struct.unpack('<i',raw[channel:channel+4])[0],
                switch=bytearray(raw)[switch],offset=switch)

def state():
    fd=attach()
    try:return parse(fd)
    finally:os.close(fd)

def put(value):
    fd=attach(True)
    try:
        offset=parse(fd)['offset'];os.lseek(fd,offset,0);os.write(fd,bytes(bytearray([value])));os.fsync(fd)
        if parse(fd)['switch']!=value:raise Unknown('not written')
    finally:os.close(fd)

def blocked(s):return bool(s['country']) and s['channel']<0 and not s['switch']

def enable():
    """Set the switch if the factory check has refused this country.  True when something was written."""
    s=state()
    if not blocked(s):return False
    with open(MARK,'w') as f:f.write(s['country']+'\n')
    put(1);log('country %s has no 5 GHz channel: country check switched off'%s['country']);return True

def restore():
    """Undo enable(); a switch set by somebody else is left alone."""
    if not os.path.lexists(MARK):return False
    if state()['switch']:put(0)
    os.unlink(MARK);return True

def base_of(pid):
    """Load address if this process is wlanmgr, else None."""
    try:
        if os.readlink('/proc/%d/exe'%pid)!=PROGRAM:return None
        with open('/proc/%d/maps'%pid) as f:
            for line in f:
                part=line.split()
                if len(part)>5 and part[5]==PROGRAM and int(part[2],16)==0:return int(part[0].split('-')[0],16)
    except (IOError,OSError,ValueError):pass
    return None

def find(seconds):
    """Wait for wlanmgr; the service group is checked often, all processes now and then."""
    end=time.time()+seconds;scan=0
    while time.time()<end:
        try:
            with open(GROUP) as f:pids=[int(x) for x in f.read().split()]
        except (IOError,OSError,ValueError):pids=[]
        if not pids and time.time()>=scan:pids=[int(x) for x in os.listdir('/proc') if x.isdigit()];scan=time.time()+.25
        for pid in pids:
            base=base_of(pid)
            if base is not None:return pid,base
        time.sleep(.02)
    raise Unknown('wlanmgr did not start')

def peek(fd,address,size):
    os.lseek(fd,address,0);data=os.read(fd,size)
    if len(data)!=size:raise Unknown('short read of memory')
    return data

def poke(fd,address,data):
    os.lseek(fd,address,0)
    if os.write(fd,data)!=len(data) or peek(fd,address,len(data))!=data:raise Unknown('memory not written')

def letters(raw):
    text=raw.decode('ascii','replace');return text if text.isalpha() and text.isupper() else '-'

def keep_country():
    """Hold the region code back in the running wlanmgr.  All expected instructions are checked before the first change."""
    with open(PROGRAM,'rb') as f:digest=hashlib.sha256(f.read()).hexdigest()
    if digest not in CODE:raise Unknown('unknown wlanmgr, memory not touched')
    code,region,driver,up=CODE[digest];pid,base=find(180);fd=os.open('/proc/%d/mem'%pid,os.O_RDWR)
    try:
        if any(peek(fd,base+a,4)!=old for a,old,_ in code):raise Unknown('unexpected instructions, memory not touched')
        for a,_,new in code:poke(fd,base+a,new)
        now=letters(peek(fd,base+driver,2));started=bytearray(peek(fd,base+up,1))[0]
        log('region code held back, pid %d, driver country so far %s, up %d'%(pid,now,started))
        if now not in ('-','DE'):
            poke(fd,base+driver,b'DE')
            log('too late for this start: works after the hotspot is switched off and on in the menu')
        for pause in (30,60):
            time.sleep(pause)
            log('region code of the car %s, driver country %s, up %d'%(letters(peek(fd,base+region,2)),letters(peek(fd,base+driver,2)),bytearray(peek(fd,base+up,1))[0]))
    finally:os.close(fd)

def watch():
    """A wlanmgr that started without the switch may write its old settings back: repeat until the next start."""
    try:os.mkdir(LOCK,0o700)
    except OSError:return
    try:
        if os.path.lexists(MARK) and state()['switch']:keep_country()
    except (IOError,OSError,Unknown) as error:log('FAIL region code: %s'%error)
    os.nice(19);last=None;count=0
    while True:
        try:
            s=state();text='country=%s channel=%d country check %s'%(s['country'] or '-',s['channel'],'off' if s['switch'] else 'on')
            if s['switch'] and count==0:log(text);return
            if text!=last:log(text);last=text
            enable()
        except (IOError,OSError,Unknown) as error:
            if str(error)!=last:last=str(error);log('FAIL '+last)
        count+=1;time.sleep(10 if count<60 else 60)

def hold(seconds=1800):
    """After removal: keep a still running wlanmgr from writing the switch back before the restart."""
    end=time.time()+seconds
    while time.time()<end:
        try:
            if state()['switch']:put(0)
        except (IOError,OSError,Unknown):pass
        time.sleep(1)

if __name__=='__main__':
    if sys.argv[1:]==['watch']:watch()
    elif sys.argv[1:]==['hold']:hold()
    else:sys.exit(2)
