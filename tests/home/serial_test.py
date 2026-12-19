import sys
import time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from tools.serial_debug import App, FrameBuilder, FrameParser, MSG_CRANE_HOME, home_diag, home_status, parse_axis
fb=FrameBuilder()
for bad in ("5","6","-1","typo",256):
    try:
        fb.crane_home(bad)
    except ValueError:
        pass
    else:
        raise AssertionError(bad)
assert parse_axis("0")==0 and parse_axis("1")==1
assert "成功" not in home_status(3)
assert "过热" in home_status(0x13) and "过流" in home_status(0x23)
assert "未校准" in home_status(0) and "失败" in home_status(11)
assert "回零中" in home_status(7)
h=bytearray(68)
h[3]=1
h[19]=2
h[29:31]=h[58:60]=bytes((184,11))
assert "禁止回零" in home_diag(h,1)
frame=fb.build(MSG_CRANE_HOME,bytes(h))
for i in range(len(frame)+1):
    parser=FrameParser()
    assert parser.feed(frame[:i])+parser.feed(frame[i:])==[(MSG_CRANE_HOME,0,bytes(h))]
print("PASS: axis, drive flags, current ceiling, split serial frames")

# Only send to a test collector, never open a port.
import struct
from tools.serial_debug import MSG_ACK, MSG_CRANE_CMD, HOME_TRIALS, HEARTBEAT_S
for k, good_dir in ((0, 0), (1, 1)):
    app = App(None, FrameBuilder(), FrameParser())
    sent, msgs = [], []
    app.send = lambda f, note: sent.append(f)
    app.emit = msgs.append
    def blocked(fn, match):
        n=len(sent)
        try:
            fn()
        except ValueError as e:
            assert match in str(e),e
        else:
            raise AssertionError("unsafe command accepted")
        assert len(sent)==n
    def reply(frame, result=0):
        app.on_frame(MSG_ACK,0,frame[4:6]+bytes([MSG_CRANE_CMD,result]))
    st=bytearray(68)
    st[:2]=bytes((3,3))
    def sample():
        app.on_frame(MSG_CRANE_HOME,0,bytes(st))
    sample()
    app.cmd_crane_home(k)
    assert sent[-1][8:-2]==bytes([7,k]) and len(sent)==1
    blocked(lambda: app.cmd_crane_home(k),"正在等待")
    st[2+k]=1
    base=4+15*k
    struct.pack_into("<BBHIHHHB",st,base,2,good_dir,(60,30)[k],8000,300,1000,60,0)
    sample()
    assert not msgs
    reply(sent[-1])
    sample()
    blocked(lambda: app.cmd_crane_home(k),"正在等待")
    struct.pack_into("<BxBBHH",st,38+16*k,2,1,3,5000,20)
    sample()
    assert "未启动回零" in msgs[-1] and len(sent)==1
    blocked(lambda: app.cmd_crane_home(k),"没有新反馈")
    blocked(lambda: app.cmd_crane_pos(k,320),"没有新反馈")
    app.crane_online=63
    app.crane_seen_at=time.monotonic()
    app.last_diag=bytes(8)+bytes([4])+bytes(7)
    blocked(lambda: app.cmd_crane_pos(k,320),"CAN")
    app.last_diag=bytes(16)
    blocked(lambda: app.cmd_crane_home(k,1),"单圈")
    app.last_pose=(0,)*8
    app.crane_online=63
    app.cmd_crane_trial(k)
    assert sent[-1][8:-2]==bytes([8,k,0])+struct.pack("<BBHIHHHB",*HOME_TRIALS[k])
    blocked(lambda: app.cmd_crane_home(k),"正在等待")
    reply(sent[-1])
    struct.pack_into("<BBHIHHHB",st,base,*HOME_TRIALS[k])
    st[38+16*k]=6
    sample()
    assert "回读一致" in msgs[-1] and len(sent)==2
    st[base+1]=good_dir
    sample()
    app.cmd_crane_home(k)
    assert len(sent)==3 and sent[-1][8:-2]==bytes([2,k,2])
    app.home_seen_at-=2
    app.cmd_crane_home(k)
    assert sent[-1][8:-2]==bytes([7,k]) and len(sent)==4
    reply(sent[-1],5)
    assert not app.home_pending[k]
    st[2+k]=0
    sample()
    app.cmd_crane_home(k)
    assert sent[-1][8:-2]==bytes([7,k])
    reply(sent[-1])
    seq, at, accepted=app.home_pending[k]
    app.home_pending[k]=(seq, at-4, accepted)
    app.crane_online &= ~(1<<(4+k))
    st[k]=255
    sample()
    assert "离线" in msgs[-1] and len(sent)==5
    app.cmd_crane_home_abort(k)
    app.cmd_crane_stop(k)
    assert [f[8] for f in sent[-2:]]==[9,3]
print("PASS: ch read-only fallback, no queued movement, temporary trial settings, ACK, single-turn warning")
print("PASS: upper and retracted home directions checked before serial TX")

assert 0 < HEARTBEAT_S < 0.12
# The regular ch path uses the speed read from each drive. It never writes it.
for k,ma,delay in ((0,1600,60),(1,1000,20)):
    app = App(None, FrameBuilder(), FrameParser())
    frames = []
    app.send = lambda f,note: frames.append(f)
    app.crane_online = 63
    app.crane_seen_at = app.home_seen_at = time.monotonic()
    app.last_pose = (0,)*8
    st=bytearray(68)
    st[:2]=bytes((3,3))
    st[2+k]=1
    struct.pack_into("<BxBBHH",st,38+16*k,2,1,3,5000,20)
    app.crane_home=st
    # 用户要求去掉参数保护范围限制：小电流/大电流/长检测时间都应能打包发送。
    for slv,current,ms in ((90,ma,delay),(40,4000,delay),(40,ma,120)):
        fb.crane_home_params_write(k,0,2,k,90,8000,slv,current,ms,0)
    for vel in (90,91):
        par=(2,k,vel,8000,40,ma,delay,0)
        struct.pack_into("<BBHIHHHB",st,4+15*k,*par)
        assert "超出本车" not in home_diag(st,k)
        assert fb.crane_home_params_write(k,0,*par)[8:-2]==bytes((8,k,0))+struct.pack("<BBHIHHHB",*par)
    app.cmd_crane_home(k)
    assert len(frames)==1 and frames[0][8:-2]==bytes((2,k,2))
print("PASS: serial ch/hs/diagnostics, parameter limits removed")
