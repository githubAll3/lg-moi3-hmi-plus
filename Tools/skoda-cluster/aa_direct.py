# Copyright 2026 lurii
# New module of the Skoda sk1989 port; not part of the upstream patch.
"""Route owner for the Android Auto cluster map.

libandroidauto.so (inside the androidauto process) decodes the phone's navigation
video, encodes the cluster window as 1280x480, muxes MPEG-TS/RTP and hands the
datagrams to this root process over a unix datagram socket.  This module only
owns the route: it detaches the factory map stream through RSI, binds the UDP
socket to the multi-screen-server source port, relays validated datagrams to the
cluster and gives the factory stream back afterwards.  No Wayland, no vendor codec.
"""
from __future__ import print_function
import os,socket,select,threading,time,errno,struct
import safeio as b
import graphics_api as g
import cluster_video as legacy
import cluster_owner
import runtime as t
import stream_feedback
import mpegts

RUNTIME=t.RUNTIME
TARGET=RUNTIME+'/target'
RELAY=RUNTIME+'/relay.sock'
STATUS='/tmp/smartlink-receiver-%d/aa-cluster.status'
STATUS_MAX_AGE=6.
STALL_SECONDS=15.   # frames arrive but nothing is sent; includes the time to obtain a fresh IDR
REFRESH_SECONDS=0   # no periodic keyframe requests: each one makes the phone send about 0.5 s of black
PACKET_GAP=.0005    # the cluster loses datagrams of large frames that arrive in one burst
PROBE=None          # optional panel test clips (diagnostic builds): zlib+base64 datagrams
PROBE_DONE='/run/smartlink/panel-test-done'
PROBE_FRAME=.1
KEY_INTERVAL=3.
OPEN_SECONDS=10.
BIND_SECONDS=2.5
MAX_FAILURES=3
SOL_IPV6=41
IPV6_MULTICAST_IF=17
IPV6_MULTICAST_HOPS=18
IPV6_MULTICAST_LOOP=19
SO_BINDTODEVICE=25
SO_PRIORITY=12
RTP_SSRC=100000
FPS=20
CROP_TOP=120
CROP_BOTTOM=120

def _options(s):
    s.setsockopt(socket.SOL_SOCKET,SO_BINDTODEVICE,(legacy.IFACE+'\0').encode('ascii'))
    s.setsockopt(socket.SOL_SOCKET,SO_PRIORITY,3)  # VLAN priority of the factory map sender
    s.setsockopt(SOL_IPV6,IPV6_MULTICAST_HOPS,255)  # hop limit seen on the factory packets
    s.setsockopt(SOL_IPV6,IPV6_MULTICAST_LOOP,0)
    s.setsockopt(SOL_IPV6,IPV6_MULTICAST_IF,_ifindex(legacy.IFACE))

def open_udp(port):
    """UDP socket bound to the factory source port (the cluster filters on it)."""
    s=socket.socket(socket.AF_INET6,socket.SOCK_DGRAM)
    try:
        _options(s);s.bind(('::',port));s.setblocking(0)
    except BaseException:
        s.close();raise
    return s

class RawUdp(object):
    """Same datagrams while the factory process still holds the port without using it."""
    def __init__(self,port):
        self.port=port;self.s=socket.socket(socket.AF_INET6,socket.SOCK_RAW,socket.IPPROTO_UDP)
        try:
            _options(self.s);self.s.setsockopt(SOL_IPV6,7,6)  # IPV6_CHECKSUM: kernel fills the UDP checksum
            self.s.setblocking(0)
        except BaseException:
            self.s.close();raise
    def sendto(self,data,dest):
        self.s.sendto(struct.pack('!HHHH',self.port,dest[1],len(data)+8,0)+data,(dest[0],0,0,0))
    def close(self):self.s.close()

def factory_sample(seconds=1.5):
    """Watch the live factory stream before the hand-off: source port, next sequence number, 90 kHz clock."""
    found=dict(port=None,seq=None,pts90=None);s=None
    try:
        s=socket.socket(getattr(socket,'AF_PACKET',17),socket.SOCK_DGRAM,socket.htons(3))
        s.bind((legacy.IFACE,3));s.settimeout(.1);end=b.now()+seconds;clock=None
        while b.now()<end:
            try:d=s.recv(2048)
            except socket.timeout:continue
            merge_sample(found,d,b.now())
            if found['port'] is not None and found['pts90'] is not None:break
    except (socket.error,OSError,ValueError):pass
    finally:
        if s is not None:s.close()
    return found

def merge_sample(found,d,now):
    if not(len(d)==1188 and ord(d[0:1])>>4==6 and ord(d[6:7])==17 and struct.unpack('!H',d[42:44])[0]==legacy.PORT):return
    try:r=mpegts.inspect_rtp(d[48:])
    except ValueError:return
    if r['ssrc']!=RTP_SSRC:return
    found['port']=struct.unpack('!H',d[40:42])[0];found['seq']=(r['seq']+1)&65535
    if 'pcr' in r:found['pts90']=r['pcr'];found['seen']=now

def _ifindex(name):
    return int(b.read('/sys/class/net/%s/ifindex'%name,32).decode('ascii').strip())

def destination():return (legacy.DEST,legacy.PORT,0,0)

def valid_datagram(d):
    # RTP v2, payload type 33 (MPEG-TS), our SSRC, whole 188-byte TS packets starting with sync bytes.
    n=len(d)
    if n<12+188 or (n-12)%188 or n>12+188*7:return False
    if ord(d[0:1])!=0x80 or (ord(d[1:2])&0x7f)!=33:return False
    if d[8:12]!=bytes(bytearray((RTP_SSRC>>24&255,RTP_SSRC>>16&255,RTP_SSRC>>8&255,RTP_SSRC&255))):return False
    return all(ord(d[i:i+1])==0x47 for i in range(12,n,188))

def capture(path,seconds,limit=400):
    """Diagnostics: copy map datagrams leaving through the cluster interface (time, length, payload records)."""
    s=None;rows=[]
    try:
        s=socket.socket(getattr(socket,'AF_PACKET',17),socket.SOCK_DGRAM,socket.htons(3))
        s.bind((legacy.IFACE,3));s.settimeout(.2);end=b.now()+seconds
        while b.now()<end and len(rows)<limit:
            try:d=s.recv(2048)
            except socket.timeout:continue
            # IPv6 header, next header UDP, destination port of the map channel
            if len(d)>48 and ord(d[0:1])>>4==6 and ord(d[6:7])==17 and struct.unpack('!H',d[42:44])[0]==legacy.PORT:
                rows.append(struct.pack('!dH',b.now(),len(d))+d)
    except Exception as exc:rows.append(struct.pack('!dH',b.now(),0)+repr(exc)[:200].encode('ascii','replace'))
    finally:
        if s is not None:s.close()
    try:
        f=open(path,'wb')
        try:f.write(b''.join(rows))
        finally:f.close()
    except (IOError,OSError):pass
    return len(rows)

def probe_frames():
    """Test clips: list of access units, each a list of ready datagrams."""
    import zlib,base64
    raw=zlib.decompress(base64.b64decode(PROBE));out=[];i=0
    while i<len(raw):
        n=struct.unpack('!H',raw[i:i+2])[0];i+=2
        out.append([raw[i+k*1128:i+(k+1)*1128] for k in range(n)]);i+=n*1128
    return out

def set_clock(ts,clock):
    """Write PCR and PTS (90 kHz) into the TS packet that starts an access unit."""
    p=bytearray(ts);o=None
    for i in range(0,len(p),188):
        if p[i+1]==0x40 and p[i+2]==17:o=i;break
    if o is None:return ts
    c=clock&0x1ffffffff
    p[o+6:o+11]=bytearray((c>>25,c>>17&255,c>>9&255,c>>1&255,(c&1)<<7|0x7e))
    h=o+5+p[o+4]+9
    p[h:h+5]=bytearray((0x21|c>>29&14,c>>22&255,c>>14&254|1,c>>7&255,c<<1&254|1))
    return bytes(p)

class Probe(object):
    """Plays the panel test clips once through the armed relay, continuing the factory sequence and clock."""
    def __init__(self,relay,live):
        self.relay=relay;self.live=dict(live);self.stop_event=threading.Event();self.complete=False;self.count=0
        self.thread=threading.Thread(target=self.run);self.thread.daemon=True;self.thread.start()
    def run(self):
        frames=probe_frames();live=self.live;seq=live.get('seq') or 0
        t0=b.now();base=(live.get('pts90') or 0)+int((t0-live.get('seen',t0))*90000)
        for k,frame in enumerate(frames):
            while True:
                left=t0+k*PROBE_FRAME-b.now()
                if self.stop_event.is_set():return
                if left<=0:break
                time.sleep(min(left,.05))
            clock=base+int((b.now()-t0)*90000)
            for j,ts in enumerate(frame):
                if not j:ts=set_clock(ts,clock)
                self.relay.send(struct.pack('!BBHII',0x80,33,seq&65535,0,RTP_SSRC)+ts);seq+=1;self.count+=1
            self.live=dict(live,seq=seq&65535,pts90=clock,seen=b.now())
        self.complete=True
    def alive(self):return self.thread.is_alive()
    def stop(self):self.stop_event.set();self.thread.join(1.)

class Relay(object):
    """Receives datagrams from the androidauto process and forwards them to the cluster."""
    def __init__(self,path,uid,gid,xattrs,opener=None):
        self.path=path;self.lock=threading.Lock();self.udp=None;self.opener=opener or open_udp;self.port=legacy.SOURCE_PORT;self.raw=False
        self.sent=0;self.rejected=0;self.errors=0;self.next_send=0.;self.stop_event=threading.Event()
        b.no_links(path)
        if os.path.lexists(path):os.unlink(path)
        self.sock=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
        old=os.umask(0o177)
        try:self.sock.bind(path)
        finally:os.umask(old)
        os.chown(path,uid,gid);os.chmod(path,0o600)
        if xattrs:b.XAttrs().put(path,xattrs)
        try:self.sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1<<20)
        except socket.error:pass
        self.thread=threading.Thread(target=self.run);self.thread.daemon=True;self.thread.start()
    def arm(self):
        """Bind the cluster socket; the factory sender must have released the port."""
        with self.lock:
            if self.udp is not None:return
            end=b.now()+BIND_SECONDS
            while True:
                try:self.udp=self.opener(self.port);self.raw=False;return
                except socket.error as exc:
                    if exc.errno!=errno.EADDRINUSE:raise
                    if b.now()>=end:self.udp=RawUdp(self.port);self.raw=True;return
                    time.sleep(.05)
    def disarm(self):
        with self.lock:
            if self.udp is not None:
                try:self.udp.close()
                finally:self.udp=None
    def run(self):
        dest=destination()
        while not self.stop_event.is_set():
            try:ready=select.select([self.sock],[],[],.2)[0]
            except (select.error,socket.error,ValueError):return
            if not ready:continue
            try:data=self.sock.recv(2048)
            except socket.error:continue
            with self.lock:
                if self.udp is None:continue
            if not valid_datagram(data):self.rejected+=1;continue
            self.send(data,dest)
    def send(self,data,dest=None):
        """Paced output with the factory RTP clock (monotonic milliseconds at the time of sending)."""
        wait=self.next_send-b.now()
        if 0<wait<.05:time.sleep(wait)
        now=b.now();self.next_send=now+PACKET_GAP
        data=data[:4]+struct.pack('!I',int(now*1000)&0xffffffff)+data[8:]
        with self.lock:
            if self.udp is None:return False
            try:self.udp.sendto(data,dest or destination());self.sent+=1;return True
            except socket.error:self.errors+=1;return False
    def close(self):
        self.stop_event.set();self.disarm()
        self.thread.join(1.)
        try:self.sock.close()
        finally:
            try:os.unlink(self.path)
            except OSError:pass

def library_status(pid):
    path=STATUS%pid
    try:
        age=time.time()-os.stat(path).st_mtime
        raw=b.read(path,2048).decode('ascii')
    except (IOError,OSError,ValueError):return None
    if age>STATUS_MAX_AGE:return None
    out={}
    for line in raw.splitlines():
        key,sep,value=line.partition('=')
        if sep:out[key]=int(value) if value.isdigit() else value
    return out

class Output(object):
    """Same surface as surface_output.Output as far as the guard/output loop uses it."""
    def __init__(self,pid,control):
        self.pid=pid;self.control=control;self.api=g.API()
        self.phase='waiting_phone';self.monitor=None;self.state=None;self.pipeline=None
        self.generation=None;self.relay=None;self.next_try=0.;self.failures=0;self.blocked=False
        self.last_dgrams=0;self.last_frames=0;self.last_progress=0.;self.error=None
        self.probe=None;self.key=0;self.next_key=0.;self.live={};self.feedback=None;self.resync=0
        self.attrs={k:v for k,v in b.XAttrs().get(RUNTIME).items() if k=='security.SMACK64'}  # label chosen by runtime.stage()
        self.meta=dict(uid=0,gid=0,mode=0o644,xattrs=self.attrs)
        self.owner=os.stat('/proc/%d'%pid)
    def pump(self):
        self.control.poll(self.generation)
        status=library_status(self.pid)
        session=bool(status and status.get('armed') and status.get('session'))
        if not session:self.blocked=False
        want=session and not self.blocked and not self.control.held()
        if self.state is None:
            if not want:
                cluster_owner.release();self.phase='waiting_phone';return False
            if b.now()<self.next_try:return False
            if not cluster_owner.acquire():self.phase='cluster_busy';return False
            try:self.open_route()
            except BaseException as exc:
                if not isinstance(exc,Exception):raise
                self.fail('open',exc)
            return False
        try:self.monitor.poll()
        except (ValueError,IOError,OSError,g.NotReady) as exc:
            self.fail('route',exc);return False
        if not want:self.close_route();return False
        if self.probe is not None:
            self.last_progress=b.now()
            if self.probe.alive():return False
            if self.probe.complete:
                try:b.atomic(PROBE_DONE,b'done\n')
                except (IOError,OSError,ValueError):pass
            self.live=self.probe.live;self.probe=None;self.start_stream();return False
        dgrams=int(status.get('datagrams',0)) if status else 0
        frames=int(status.get('frames',0)) if status else 0
        if dgrams!=self.last_dgrams:self.last_dgrams=dgrams;self.last_progress=b.now();self.failures=0
        elif status and frames==self.last_frames:self.last_progress=b.now()  # a still map sends nothing: not a stall
        self.last_frames=frames
        self.poll_resync()
        self.phase='streaming' if status and status.get('phase')=='streaming' else 'handoff'
        if b.now()-self.last_progress>STALL_SECONDS:self.fail('stalled',ValueError('no cluster datagrams'))
        return False
    def open_route(self):
        self.phase='handoff'
        ready=legacy.Ready(self.api);end=b.now()+OPEN_SECONDS
        while not ready.poll():
            if b.now()>end:raise ValueError('Graphics route not ready: %s'%ready.reason)
            time.sleep(.2)
        if self.relay is None:self.relay=Relay(RELAY,self.owner.st_uid,self.owner.st_gid,self.attrs)
        self.state=legacy.prepare(self.api)
        live=factory_sample()
        if live['port'] is not None:self.relay.port=live['port']
        self.live=live
        legacy.detach_native(self.api,self.state)
        self.monitor=legacy.ContractMonitor(self.state)
        self.relay.arm()
        self.last_dgrams=0;self.last_progress=b.now()
        if PROBE and not os.path.lexists(PROBE_DONE):self.probe=Probe(self.relay,self.live);self.phase='panel-test';return
        self.start_stream()
    def start_stream(self):
        self.write_target()
        if self.state.get('stream_uri'):self.feedback=stream_feedback.Feedback(self.state['stream_uri']);self.resync=0
        self.last_dgrams=0;self.last_progress=b.now()
    def write_target(self):
        target=('relay=%s\nfps=%d\ncrop_top=%d\ncrop_bottom=%d\nrefresh=%d\nkey=%d\n'%(RELAY,FPS,CROP_TOP,CROP_BOTTOM,REFRESH_SECONDS,self.key)).encode('ascii')
        live=self.live
        if live.get('seq') is not None:target+=('seq=%d\n'%live['seq']).encode('ascii')
        if live.get('pts90') is not None:target+=('pts90=%d\n'%(live['pts90']+int((b.now()-live['seen'])*90000))).encode('ascii')
        b.atomic(TARGET,target,self.meta)
    def poll_resync(self):
        """The cluster asked for a decodable picture (map view opened, packet loss): request a keyframe."""
        if self.feedback is None:return
        serial=self.feedback.snapshot()['serial']
        if serial!=self.resync and b.now()>=self.next_key:
            self.resync=serial;self.key+=1;self.next_key=b.now()+KEY_INTERVAL;self.write_target()
    def close_route(self):
        """Stop our sender first, then give the stream back to the factory."""
        try:
            if self.probe is not None:self.probe.stop();self.probe=None
            try:os.unlink(TARGET)
            except OSError as exc:
                if exc.errno!=errno.ENOENT:raise
            if self.relay is not None:self.relay.disarm()
            if self.feedback is not None:
                try:self.feedback.close()
                finally:self.feedback=None
            if self.monitor is not None:
                try:self.monitor.close()
                finally:self.monitor=None
            if self.state is not None:
                legacy.recover();self.state=None
        finally:
            if self.state is None:cluster_owner.release()
            self.phase='waiting_phone'
    def fail(self,stage,exc):
        self.error='%s: %s'%(stage,str(exc)[:200]);self.failures+=1
        try:self.close_route()
        except BaseException as cleanup:
            if not isinstance(cleanup,Exception):raise
            self.error+=' | restore: %s'%str(cleanup)[:200]
        self.next_try=b.now()+3.
        if self.failures>=MAX_FAILURES:self.blocked=True;self.failures=0
        self.phase='failed'
    def wait(self):time.sleep(.1 if self.state is not None else .25)
    def close(self):
        try:self.close_route()
        finally:
            try:
                if self.relay is not None:self.relay.close()
            finally:
                self.api.close();cluster_owner.release()
