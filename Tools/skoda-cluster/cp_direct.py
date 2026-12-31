# Copyright 2026 lurii
# New module of the Skoda port; not part of the upstream patch.
"""CarPlay cluster map without decoding: the phone sends 1280x480 H.264, libcpsend.so
passes it to the cluster as MPEG-TS/RTP.  This module owns the route: it detaches the
factory map stream, opens the socket, starts the native sender and gives the factory
stream back when the session, the sender or the menu setting ends.
"""
from __future__ import print_function
import ctypes as C,errno,os,socket,time
import safeio as b
import graphics_api as g
import cluster_video as legacy
import cluster_owner
import aa_direct as net
import runtime as t
import stream_feedback
from frame_source import Capture

FIELDS=('frames','idrs','datagrams','bytes','errors','gaps','need','sequence','width','height','profile','running','last','bad_size','max_au','pts90','rtp_seq','beat')
IDR_SECONDS=3.      # a lost datagram is repaired by the next keyframe; the phone answers these requests without a pause
OPEN_SECONDS=10.
FIRST_PICTURE_SECONDS=12.
MAX_FAILURES=3
PINNED={'width':1280,'height':480}

def trace(msg):
    try:
        if not os.path.isdir('/data/smartlink-trace'):return
        path='/data/smartlink-trace/cp-direct.log'
        try:big=os.stat(path).st_size>200000
        except OSError:big=False
        f=open(path,'w' if big else 'a')
        try:f.write('%.1f %s\n'%(time.time()%100000,msg))
        finally:f.close()
    except Exception:pass

class Sender(object):
    def __init__(self,directory):
        path=directory+'/video.queue';b.no_links(path)
        lib=C.CDLL(os.path.join(os.path.dirname(os.path.abspath(__file__)),'libcpsend.so'));p=C.c_void_p;u=C.c_uint
        for name,args,ret in (('open',[C.c_char_p],p),('start',[p,C.c_int,C.c_int,C.c_int,u,u,C.c_uint64],C.c_int),
                              ('snapshot',[p,C.POINTER(C.c_uint64),C.c_int],C.c_int),('stop',[p],C.c_int),('close',[p],C.c_int)):
            fn=getattr(lib,'cps_'+name);fn.argtypes=args;fn.restype=ret
        self.lib=lib;self.handle=lib.cps_open(path.encode('ascii'))
        if not self.handle:raise ValueError('CarPlay video queue unavailable')
    def start(self,fd,raw_port,generation,seq,pts90):
        if self.lib.cps_start(self.handle,fd,raw_port,legacy.PORT,generation,seq,pts90):raise ValueError('CarPlay sender start')
    def snapshot(self):
        raw=(C.c_uint64*len(FIELDS))()
        if self.lib.cps_snapshot(self.handle,raw,len(raw)):raise ValueError('CarPlay sender snapshot')
        return dict(zip(FIELDS,[int(x) for x in raw]))
    def stop(self):
        if self.handle and self.lib.cps_stop(self.handle):raise ValueError('CarPlay sender did not stop; route must not be restored')
    def close(self):
        if self.handle:
            if self.lib.cps_close(self.handle):raise ValueError('CarPlay sender did not stop; route must not be restored')
            self.handle=None

def open_socket(port):
    """Connected socket on the factory source port; a raw one when the factory process still holds the port."""
    end=b.now()+net.BIND_SECONDS
    while True:
        try:s=net.open_udp(port);raw=0;break
        except socket.error as exc:
            if exc.errno!=errno.EADDRINUSE:raise
            if b.now()>=end:s=net.RawUdp(port).s;raw=port;break
            time.sleep(.05)
    try:s.connect(net.destination() if not raw else (legacy.DEST,0,0,0))
    except BaseException:s.close();raise
    return s,raw

class Output(object):
    """Same surface as surface_output.Output as far as the output worker uses it."""
    def __init__(self,pid,control):
        self.pid=pid;self.control=control;self.api=g.API();self.reader=Capture(pid)
        self.generation=None;self.sender=None;self.sock=None;self.state=None;self.monitor=None;self.feedback=None
        self.phase='waiting_phone';self.failures=0;self.blocked=None;self.next_try=0.;self.next_idr=0.;self.resync=0;self.traced=0.
        self.opened=0.;self.last={};self.resumed=0.
    def live(self):
        try:state=self.reader.state()
        except (IOError,OSError,ValueError):return None
        return state[0] if state and not state[1] else None
    def pump(self):
        generation=self.live();self.control.poll(generation)
        if self.state is None:
            if generation is None or generation==self.blocked or self.control.held():
                cluster_owner.release();self.phase='waiting_phone';return False
            if b.now()<self.next_try:return False
            if not cluster_owner.acquire():
                if self.phase!='cluster_busy':trace('cluster busy')
                self.phase='cluster_busy';return False
            self.generation=self.reader.generation=generation
            try:self.open_route()
            except Exception as exc:self.fail('open',exc)
            return False
        if generation!=self.generation or self.control.held():
            trace('close: %s'%('session ended' if generation!=self.generation else 'map switched off'));self.close_route();return False
        if not self.sender.snapshot()['running']:
            time.sleep(.3)      # the queue ends a moment before the session file says so
            if self.live()!=self.generation:trace('close: session ended');self.close_route();return False
        try:
            self.monitor.poll();self.watch()
        except (ValueError,IOError,OSError,g.NotReady) as exc:self.fail('route',exc)
        return False
    def watch(self):
        now=b.now();s=self.last=self.sender.snapshot()
        if s['bad_size']:raise ValueError('phone picture is %dx%d, not 1280x480'%(s['width'],s['height']))
        if not s['running']:raise ValueError('sender ended')
        if now-s['beat']/1e9>5.:raise ValueError('sender stopped polling')
        if self.phase=='handoff' and s['frames']:self.phase='streaming';self.failures=0;trace('first picture %r'%(s,))
        if self.phase=='handoff':
            # no picture yet: the phone may keep the scene paused
            if now-self.opened>=3. and now-self.resumed>=5.:self.reader.request_resume();self.resumed=now
            if now-self.opened>FIRST_PICTURE_SECONDS:raise ValueError('no CarPlay picture')
        serial=self.feedback.snapshot()['serial'];asked=serial!=self.resync
        if (asked and now>=self.next_idr-IDR_SECONDS+.5) or (s['need'] and now>=self.next_idr-IDR_SECONDS+.5) or now>=self.next_idr:
            self.resync=serial;self.next_idr=now+IDR_SECONDS;self.reader.request_idr(urgent=bool(s['need'] or asked))
        if now-self.traced>10.:self.traced=now;trace('sent %r'%(s,))
    def open_route(self):
        self.phase='handoff';trace('open generation=%d'%self.generation)
        self.sender=Sender(self.reader.directory)
        ready=legacy.Ready(self.api);end=b.now()+OPEN_SECONDS
        while not ready.poll():
            if b.now()>end:raise ValueError('Graphics route not ready: %s'%ready.reason)
            time.sleep(.2)
        self.state=legacy.prepare(self.api);live=net.factory_sample()
        legacy.detach_native(self.api,self.state)
        self.monitor=legacy.ContractMonitor(self.state)
        self.sock,raw=open_socket(live['port'] or legacy.SOURCE_PORT)
        pts=0 if live['pts90'] is None else live['pts90']+int((b.now()-live['seen'])*90000)
        self.feedback=stream_feedback.Feedback(self.state['stream_uri']);self.resync=0
        self.sender.start(self.sock.fileno(),raw,self.generation,live['seq'] or 0,pts)
        # ownership record for the steering-wheel zoom bridge
        self.state.update(stage='carplay_video',projection_source='carplay',source_pid=self.pid,output_pid=os.getpid(),output_stamp=t.stamp(os.getpid()))
        legacy.save(self.state)
        self.opened=b.now();self.resumed=0.;self.next_idr=self.opened+IDR_SECONDS;self.reader.request_idr(urgent=True)
        trace('route open, factory %r raw=%d'%(live,raw))
    def close_route(self):
        """Our sender stops first, then the stream goes back to the factory map."""
        try:
            if self.sender is not None:self.sender.close();self.sender=None
            if self.sock is not None:self.sock.close();self.sock=None
            if self.feedback is not None:
                try:self.feedback.close()
                finally:self.feedback=None
            if self.monitor is not None:
                try:self.monitor.close()
                finally:self.monitor=None
            if self.state is not None:legacy.recover();self.state=None
        finally:
            if self.state is None:cluster_owner.release()
            self.phase='waiting_phone'
    def fail(self,stage,exc):
        self.failures+=1;trace('FAIL %s: %s (%s) n=%d last=%r'%(stage,str(exc)[:200],type(exc).__name__,self.failures,self.last))
        self.close_route();self.next_try=b.now()+3.
        if self.failures>=MAX_FAILURES:self.blocked=self.generation;self.failures=0
    def wait(self):time.sleep(.1 if self.state is not None else .25)
    def close(self):
        try:self.close_route()
        finally:self.reader.close();self.api.close();cluster_owner.release()
