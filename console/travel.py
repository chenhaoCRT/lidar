"""Gimbal moves that always run to the end. Feedback only trims what is still outstanding or takes
back a command the firmware ran twice; it never cancels a move. What still stops one is the
operator stop, the travel boundary, a position timeout and a driver fault.

A tilt that has to be right (a limit, the start of a scan) is reached through the tilt reading, not
the encoder alone: in a continuous move the axis turns 3 to 4 % less than the encoder counts, at
30 rpm as at 60 (measured on 2026-12-22 and 23), while single steps of 0.1 to 0.5 degrees are exact."""
import time

SPEED=60    # motor rpm while travelling: 7.2 degrees per second at the gimbal (50:1)
CHUNK=25    # encoder counts per streamed target: 0.5 degree
LEAD=100    # counts that may be commanded but not yet travelled: a quarter second at full speed
TOL=.75     # counts; closer than this counts as arrived
STILL=.05   # counts; the encoder resolves 0.022, so at rest readings may still toggle by one step
NEAR=.1     # degrees; a tilt reading this close to the requested one counts as reached

def require(ok,why):
    if not ok: raise RuntimeError(why)

def rest(m,sleep,clock,timeout,delay=0):
    """Encoder position once four readings in a row agree, or None if the axis is still moving
    after the timeout."""
    sleep(delay)
    readings=[]
    end=clock()+timeout
    while True:
        readings=(readings+[m.get_position()])[-4:]
        if len(readings)==4 and max(readings)-min(readings)<STILL: return readings[-1]
        if clock()>end: return None
        sleep(.03)

def settled(sample,sleep,clock,seconds=10,near=None):
    """Tilt once eight readings in a row agree and, given `near`, once they are close to it. A
    reading that never settles does not stop the job: after `seconds` the latest one stands."""
    end=clock()+seconds
    recent=[]
    while True:
        p=sample()
        recent=(recent+[p])[-8:]
        if (len(recent)==8 and max(recent)-min(recent)<.03 and (near is None or abs(p-near)<NEAR)) or clock()>end:
            return p
        sleep(.05)

def glide(m,counts,stopped,trace,update=None,sleep=time.sleep,clock=time.monotonic):
    """Move the motor by counts encoder counts in one continuous run; returns the degrees travelled,
    signed like the pitch axis. Half-degree targets are streamed so the axis never stops between
    them; the encoder reading only decides how much is still outstanding. Whatever the stream leaves
    over (at most 3 degrees) is trimmed afterwards."""
    total=abs(counts)
    d=1 if counts>=0 else -1
    origin=m.get_position()
    m.set_position_profile(SPEED,400,400)
    trace('glide',counts,origin)
    issued=0
    done=0
    moved=0
    idle=0
    deadline=clock()+5+4*total/(SPEED*6)
    shown=-1
    while issued<total or done<total-TOL:
        if stopped(): raise RuntimeError('operator stop')
        if clock()>deadline: raise RuntimeError('position timeout')
        if issued<total and issued-done<LEAD:
            # Top the lead back up, in targets of at most half a degree.
            fill=min(LEAD-(issued-done),total-issued)
            while fill>0:
                size=min(CHUNK,fill)
                m.move_relative(size*d)
                issued+=size
                fill-=size
        sleep(.04)
        now=m.get_position()-origin
        # Everything sent and the axis no longer moving: a command did not take. Trim below.
        idle=idle+1 if issued==total and abs(now-moved)<STILL else 0
        moved=now
        done=d*moved
        if idle>=15: break
        if update is not None and clock()-shown>=.25:
            shown=clock()
            update(moved/50)
    pos=rest(m,sleep,clock,5,.15)
    for _ in range(6):
        error=None if pos is None else total-d*(pos-origin)
        if error is None or abs(error)<=TOL: break
        trace('trim',round(error,3))
        m.move_relative(max(-CHUNK,min(CHUNK,error))*d)
        pos=rest(m,sleep,clock,5,.12)
    if pos is None: raise RuntimeError('position timeout')
    trace('arrived',round(d*(pos-origin),3),total)
    return (pos-origin)/50

def reach(m,goal,sample,stopped,trace,update=None,sleep=time.sleep,clock=time.monotonic,passes=4,start=None):
    """Bring the axis to the tilt `goal`: continuous moves, each one as long as the tilt reading says
    is still missing. `sample` must answer at once once the axis has stopped (an accelerometer tilt,
    not an angle that creeps for seconds after a fast move). Returns the final reading.

    A reading that does not come at least half way towards the goal after a move does not describe
    the axis, so it is not chased any further: the axis then stays where the encoder put it."""
    p=start if start is not None else sample()
    for _ in range(passes):
        gap=goal-p
        if abs(gap)<=NEAR: break
        before=p
        glide(m,round(gap*50,4),stopped,trace,None if update is None else lambda moved:update(before+moved),sleep,clock)
        # The reading trails a long move for a moment; give it half a second before it is believed.
        sleep(.5)
        p=sample()
        if abs(goal-p)>abs(gap)/2:
            trace('reading did not follow',p,goal)
            break
    trace('reached',p,goal)
    return p

def advance(m,sample,p,step,d,stopped,sleep,trace):
    """One scan step of `step` degrees towards d, from the pitch `p` the caller knows the axis is at.
    The command always goes out and the step always completes: an encoder reading that disagrees only
    trims the difference, so a command the firmware ran twice is taken back at once. Only the
    operator stop and the travel boundary cancel it. Returns the tilt reading after the step."""
    origin=m.get_position()
    expected=step*50
    def move(delta,pitch):
        require(-81.4<pitch+delta<=29.95,'target boundary')
        require(not stopped(),'operator stop')
        m.move_relative(round(delta*50,4))
        m.wait_for(lambda line:line.startswith('RPos Success!'),.4+step*.6)
        sleep(.18)
        return read()
    def read():
        q=sample()
        pos=m.get_position()
        trace('position',pos,q)
        return q,(pos-origin)*d
    q,travel=move(step*d,p)
    # A reading outside this span says nothing about the axis, so it is logged and left alone.
    for _ in range(3):
        if abs(travel-expected)<=TOL or not -CHUNK<=travel<=2*expected+CHUNK: break
        trace('correct',travel,expected)
        q,travel=move((expected-travel)/50*d,p+travel*d/50)
    if abs(travel-expected)>TOL: trace('unresolved',travel,expected)
    return q
