"""Windows foreground-only Space edge reader. No key injection or hooks."""
import ctypes
import time

class Edge:
    def __init__(self):
        self.down=None

    def sample(self,focused,pressed=False):
        if not focused:
            self.down=None
            return False
        fire=self.down is False and pressed
        self.down=pressed
        return fire

import os,queue,socket,struct,threading

def owner(table,client_port):
    # Match only this in-progress loopback request, client side.
    loop=socket.inet_aton('127.0.0.1')
    for i in range(struct.unpack_from('<I',table)[0]):
        state,local,lp,remote,rp,pid=struct.unpack_from('<I4sI4sII',table,4+24*i)
        if state==5 and local==remote==loop and socket.ntohs(lp & 65535)==client_port and socket.ntohs(rp & 65535)==5000:
            return pid
    return None

def identify(session,port):
    if os.name!='nt' or not port:return
    now=time.perf_counter()
    if now<getattr(session,'next_check',0):return
    session.next_check=now+.8
    try:
        from ctypes import wintypes as w
        get=ctypes.windll.iphlpapi.GetExtendedTcpTable
        get.argtypes=[ctypes.c_void_p,ctypes.POINTER(w.DWORD),w.BOOL,w.DWORD,ctypes.c_int,w.DWORD]
        size=w.DWORD()
        if get(None,ctypes.byref(size),False,2,5,0)!=122:return
        buf=ctypes.create_string_buffer(size.value+4096)
        size.value=len(buf)
        if get(buf,ctypes.byref(size),False,2,5,0)==0:
            pid=owner(buf.raw,int(port))
            if pid:
                session.client=(pid,now)
                session.next_check=now+4
    except (OSError,ValueError,AttributeError,struct.error,ctypes.ArgumentError):
        return

def eligible(pid,client,manual,now,frame):
    if not pid or frame is None or not 0<=now-frame<=1.5:return False
    if manual is not None:return pid==manual
    return bool(client and pid==client[0] and 0<=now-client[1]<10)

tones={'ready':[(640,95),(1100,130)],'mark':[(1250,75)],'linked':[(690,140)],
       'warn':[(300,220),(300,220)],'off':[(440,100)]}

def audio(session):
    import winsound
    jobs=queue.SimpleQueue()
    def play():
        while True:
            name=jobs.get()
            if not name:return
            try:
                for freq,length in tones[name]:
                    winsound.Beep(freq,length)
                    time.sleep(.055)
            except RuntimeError:
                winsound.MessageBeep()
    threading.Thread(target=play,daemon=True).start()
    session.sound=jobs.put

def run(session):
    from ctypes import wintypes as w
    user=ctypes.WinDLL('user32',use_last_error=True)
    user.GetForegroundWindow.restype=w.HWND
    user.GetAsyncKeyState.argtypes=[ctypes.c_int]
    user.GetAsyncKeyState.restype=ctypes.c_short
    user.GetWindowThreadProcessId.argtypes=[w.HWND,ctypes.POINTER(w.DWORD)]
    user.GetWindowThreadProcessId.restype=w.DWORD
    def down(key):return bool(user.GetAsyncKeyState(key)&0x8000)
    audio(session)
    toggle=Edge();space=Edge()
    active=False;manual=None;since=None;alerted=False
    print('시뮬레이터 화면을 열면 자동 연결됩니다. 상승음이 없을 때만 F8 한 번.',flush=True)
    while True:
        hwnd=user.GetForegroundWindow()
        p=w.DWORD()
        if hwnd:user.GetWindowThreadProcessId(hwnd,ctypes.byref(p))
        now=time.perf_counter()
        obs=session.current
        frame=obs[1] if obs and not session.clock.pending else None
        if toggle.sample(True,down(0x77)) and p.value and frame is not None:
            manual=None if manual==p.value else p.value
            print('[연결 방식]', '지정한 창' if manual else '자동',flush=True)
        ready=eligible(p.value,getattr(session,'client',None),manual,now,frame)
        if ready and not active:
            session.sound('ready')
            print('[연결] Space 자동 표시 ON',flush=True)
        if not ready and active:session.sound('off')
        active=ready
        if frame is not None and now-frame<=1.5 and not ready:
            if since is None:since=now
            if not alerted and now-since>5 and not getattr(session,'client',None):
                session.sound('warn');alerted=True
        else:since=None
        if space.sample(ready,down(0x20) if ready else False) and hwnd==user.GetForegroundWindow():
            session.mark()
        if session.marked is not None and now-session.marked>6:
            with session.lock:
                if session.marked is not None and now-session.marked>6:
                    session.marked=None
                    session.sound('warn')
                    print('[시간 초과] 표시 후 6초 이내 결과 없음',flush=True)
        time.sleep(.006 if ready else .02)
