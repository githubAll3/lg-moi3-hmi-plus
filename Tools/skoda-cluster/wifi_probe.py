# -*- coding: utf-8 -*-
# Copyright 2026 lurii
"""Read-only record of why wireless Android Auto / CarPlay is or is not offered.

Every change of the access point state, as wlanmgr and sdcm hold it in memory, goes to /data/smartlink-trace/wifi-state.log.
Nothing is changed on the unit.  The network name, password and hardware addresses are never written.
Works only with the two known MU1941 programs (checked by hash); with any other it says so and stops.
"""
from __future__ import print_function
import hashlib,os,re,select,socket,struct,subprocess,sys,time

TRACE='/data/smartlink-trace'
LOCK='/run/smartlink-wifi-probe'
WLAN=('/lge/app_rw/wlan/wlanmgr','e20d948bc8aacbb2e538a68757469bf80883bab95dd621a483324f97c705c14b')
SDCM=('/lge/app_rw/smartlink/dcmanager/sdcm','7834fe9fad8d5a57c76faeeccb297a12b82c2499229c2200328ba9e9c3b4668e')
WLMIB=0x20bc38; DRIVER=0x22b170                                 # wlanmgr: service state, driver state
BAND=0x396020; UISWITCH=0x3a9779; CHANGING=0x3a97b0; AAREADY=0x3a9775   # sdcm: DcmUtil static members
WL='/lge/app_rw/wlan/wl'

def write(name,text,limit=300000):
    path=TRACE+'/'+name
    try:
        full=os.path.exists(path) and os.stat(path).st_size>limit
        with open(path,'w' if full else 'a') as f:f.write(text)
    except (IOError,OSError):pass

def say(text):write('wifi-state.log','%s up %d  %s\n'%(time.strftime('%Y-%m-%d %H:%M:%S'),uptime(),text))

def uptime():
    try:
        with open('/proc/uptime') as f:return int(float(f.read().split()[0]))
    except (IOError,OSError,ValueError):return -1

def known(program):
    h=hashlib.sha256()
    try:
        with open(program[0],'rb') as f:
            for block in iter(lambda:f.read(1<<18),b''):h.update(block)
    except (IOError,OSError):return False
    return h.hexdigest()==program[1]

class Process(object):
    """Memory of a running program; found again after a restart."""
    def __init__(self,path):self.path=path;self.pid=None;self.base=0
    def find(self):
        if self.pid:
            try:
                if os.readlink('/proc/%d/exe'%self.pid)==self.path:return True
            except OSError:pass
        self.pid=None
        for name in os.listdir('/proc'):
            if not name.isdigit():continue
            try:
                if os.readlink('/proc/%s/exe'%name)!=self.path:continue
                with open('/proc/%s/maps'%name) as f:
                    for line in f:
                        part=line.split()
                        if len(part)>5 and part[5]==self.path and int(part[2],16)==0:self.base=int(part[0].split('-')[0],16);self.pid=int(name);return True
            except (IOError,OSError):continue
        return False
    def read(self,address,size):
        fd=os.open('/proc/%d/mem'%self.pid,os.O_RDONLY)
        try:os.lseek(fd,self.base+address,0);data=os.read(fd,size)
        finally:os.close(fd)
        if len(data)!=size:raise ValueError('short read')
        return data

def signed(data,at):return struct.unpack('b',data[at:at+1])[0]
def number(data,at):return struct.unpack('<i',data[at:at+4])[0]

def wlan_state(p):
    raw=p.read(WLMIB,1232)
    if raw[:7]!=b'191128\0':return dict(error='wlanmgr state not ready')
    drv=p.read(DRIVER,544)
    country=re.sub('[^A-Z]','',drv[140:142].decode('ascii','replace'))
    region=re.sub('[^A-Z]','',raw[0x44f:0x451].decode('ascii','replace'))
    return dict(region=region or '-',check='off' if signed(raw,125) else 'on',driver_country=country or '-',driver_bands=number(drv,504),driver_up=signed(drv,508),
                mode=number(drv,8),ap_on=signed(raw,16),coding_ready='%x'%struct.unpack('<Q',raw[408:416])[0],
                c_wlan=signed(raw,384),c_5ghz=signed(raw,385),c_ap2=signed(raw,388),c_ap5=signed(raw,389),
                prod=signed(raw,400),prod_off=signed(raw,401),gem_ap2=signed(raw,1222),gem_ap5=signed(raw,1223),
                freq5=number(raw,628),freq2=number(raw,796),power=signed(raw,1098),clamp=signed(raw,1096))

def sdcm_state(p):
    return dict(band=number(p.read(BAND,4),0),ui_switch=signed(p.read(UISWITCH,1),0),changing=signed(p.read(CHANGING,1),0),aa_ready=signed(p.read(AAREADY,1),0))

def verdict(w,s):
    """The first gate that is closed, in the order the factory programs test them."""
    if not w or 'error' in w:return 'wlanmgr is not running or not ready'
    if w['check']=='on':return 'country check is still on'
    if w['c_wlan']!=1:return 'CODING: Wi-Fi module is not activated (0x0B43)'
    if w['c_ap5']!=1:return 'CODING: 5 GHz access point is not enabled (0x0555)'
    if w['ap_on']!=1:return 'MENU: the hotspot is switched off'
    if w['gem_ap5']==0:return 'engineering menu: 5 GHz access point is off'
    if w['prod']==1 and w['prod_off']!=1:return 'CODING: production mode keeps Wi-Fi off (0x04FE)'
    if w['driver_bands'] not in (2,3):return 'driver has no 5 GHz channel for country '+w['driver_country']
    if not w['mode']&2:return 'wlanmgr has not switched the 5 GHz access point on (mode %x)'%w['mode']
    if not s:return 'access point 5 GHz is on; sdcm is not running'
    if s['changing']:return 'sdcm: country change in progress'
    if s['band']==5:return 'sdcm: has not been told the access point band yet'
    if s['band']==1:return 'sdcm: thinks the access point is 2.4 GHz only'
    return 'unit side is ready for wireless (sdcm band %d)'%s['band']

def line(name,d):return name+': '+' '.join('%s=%s'%(k,d[k]) for k in sorted(d))

def run(args):
    """A short query command; killed after 3 s."""
    try:p=subprocess.Popen(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,close_fds=True)
    except OSError as error:return str(error)
    end=time.time()+3
    while p.poll() is None and time.time()<end:time.sleep(.05)
    if p.poll() is None:p.kill();p.wait();return 'timeout'
    return p.stdout.read(4000).decode('ascii','replace')

def radio():
    out=[]
    try:names=sorted(n for n in os.listdir('/sys/class/net') if n.startswith('wl'))
    except OSError:names=[]
    for n in names:
        try:
            with open('/sys/class/net/%s/operstate'%n) as f:state=f.read().strip()
        except (IOError,OSError):state='?'
        out.append('%s=%s/%s'%(n,state,' '.join(run([WL,'-i',n,'chanspec']).split())[:60]))
    if names:out.append('country '+' '.join(run([WL,'-i',names[0],'country']).split())[:60])
    return 'radio: '+('; '.join(out) or 'no interface')

MAC=re.compile(r'(?i)\b(?:[0-9a-f]{2}[:_-]?){5}[0-9a-f]{2}\b')
SECRET=re.compile(r'(?i)ssid|psk|pass|credential|\bkey|secret|serial|address|name')
WANTED=re.compile(r'(?i)wireless|aawl|wifi|wlan|2\.4GHz|5GHz|country|\[HDLR\]|\[RE_A\]|\[DDSC\]|WL#')

class Dlt(object):
    """Messages of the factory log service, if it listens on this unit: only the lines about the wireless decision."""
    def __init__(self):self.s=None;self.next=0;self.buffer=b'';self.told=False;self.last=''
    def poll(self,seconds):
        end=time.time()+seconds
        if self.s is None and time.time()>=self.next:
            self.next=time.time()+30;s=socket.socket(socket.AF_INET,socket.SOCK_STREAM);s.settimeout(1)
            try:s.connect(('127.0.0.1',3490));s.setblocking(0);self.s=s;say('log service: connected')
            except (IOError,OSError,socket.error) as error:
                s.close()
                if not self.told:self.told=True;say('log service: %s'%error)
        while time.time()<end:
            if self.s is None:time.sleep(max(0,end-time.time()));return
            if not select.select([self.s],[],[],max(0,end-time.time()))[0]:return
            try:data=self.s.recv(65536)
            except (IOError,OSError,socket.error):data=b''
            if not data:self.s.close();self.s=None;continue
            self.feed(data)
    def feed(self,data):
        self.buffer=(self.buffer+data)[-200000:];cut=max(0,len(self.buffer)-400)
        for m in re.finditer(br'[ -~]{12,}',self.buffer):
            if m.end()>cut:break
            text=m.group().decode('ascii')
            if WANTED.search(text) and not SECRET.search(text):
                text=MAC.sub('xx',text)[:300]
                if text!=self.last:self.last=text;write('wifi-dlt.log','%d %s\n'%(uptime(),text),400000)
        self.buffer=self.buffer[cut:]

def main():
    for _ in range(60):                         # the folder appears on the first start after installation
        if os.path.isdir(TRACE):break
        time.sleep(1)
    else:return
    try:os.mkdir(LOCK,0o700)
    except OSError:return
    os.nice(19);say('--- start, boot')
    ok=known(WLAN),known(SDCM)
    if not ok[0]:say('wlanmgr is another version: no state');return
    wlan=Process(WLAN[0]);sdcm=Process(SDCM[0]);dlt=Dlt();seen={};tick=0;limit=time.time()+5400
    while time.time()<limit:
        w=s=None
        try:w=wlan_state(wlan) if wlan.find() else None
        except (IOError,OSError,ValueError) as error:w=dict(error=str(error))
        try:s=sdcm_state(sdcm) if ok[1] and sdcm.find() else None
        except (IOError,OSError,ValueError) as error:seen['sdcm error']=str(error)
        now={'result':verdict(w,s),'wlanmgr':line('wlanmgr',w or {}),'sdcm':line('sdcm',s or {})}
        if 'sdcm error' in seen:now['error']='sdcm: '+seen.pop('sdcm error')
        if tick%10==0:now['radio']=radio()
        for key in ('result','wlanmgr','sdcm','error','radio'):
            if key in now and now[key]!=seen.get(key):seen[key]=now[key];say(('RESULT ' if key=='result' else '')+now[key])
        tick+=1;dlt.poll(3)

if __name__=='__main__':main()
