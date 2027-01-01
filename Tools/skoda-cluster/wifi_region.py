# -*- coding: utf-8 -*-
# Copyright 2026 lurii
"""Wireless Android Auto / CarPlay where the factory country check leaves the access point without a 5 GHz channel.

wlanmgr keeps its settings in wlmib.conf.  The file has a factory switch, "disable_geo": with it wlanmgr takes the 5 GHz
channel from the car's coding, starts with country DE and does not follow the country any more.  Only this one byte is
ever written, in place, so owner, mode and labels of the file stay as they are.  The hotspot name and password in the same
file are neither logged nor copied.
"""
from __future__ import print_function
import os,stat,struct,sys,time

CONF='/data/lge/wlan/wlmib.conf'
MARK='/data/smartlink-wifi-region'      # the switch was set by this package, not by the owner of the car
LOCK='/run/smartlink-wifi-region'
LOG='/data/smartlink-trace/wifi-region.log'
#        size  version      country  channel  switch
LAYOUTS={128:(b'191128\0',  115,     120,     125),      # MU1941
         132:(b'200331\0',  120,     124,     129)}      # MU1989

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

def watch():
    """A wlanmgr that started without the switch may write its old settings back: repeat until the next start."""
    try:os.mkdir(LOCK,0o700)
    except OSError:return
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
