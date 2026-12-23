"""A simulated gimbal axis on a fake clock, for offline tests. Commands move a target; the axis
follows it at the travelling speed of console/travel.py. Faults of the real driver board can be
switched on: a command run twice, a command dropped, a command only partly executed, an axis that
does not move at all. The serial link can be made slow, and the encoder reading can be made to
toggle by one encoder step. While targets are queued ahead (travelling speed) the axis can be made
to turn less than its encoder counts, as the real one did at 60 rpm."""
import travel

FAULTS=dict(duplicate=0,drop=0,short=0,stuck=False,latency=.012,jitter=False,loss=0)

class Axis:
    def __init__(self,**faults):
        for name,value in FAULTS.items(): setattr(self,name,faults.get(name,value))
        self.now=1000.
        self.pos=0          # what the encoder reports
        self.true=0         # where the axis really is
        self.target=0
        self.calls=[]
        self.reads=0
        self.stops=0
        self.profile=None
        self.modes=[]
        self.moved=False
        self.resting=True
        self.at_rest=self.now
        self.halts=[]    # (time, seconds): the axis ran out of queued travel in the middle of a move
        self.path=[]
    def clock(self): return self.now
    def sleep(self,dt):
        end=self.now+dt
        while self.now<end and not self.stuck and self.pos!=self.target:
            step=min(.005,end-self.now)
            self.now+=step
            left=self.target-self.pos
            move=max(-travel.SPEED*6*step,min(travel.SPEED*6*step,left))
            self.pos+=move
            self.true+=move*(1-self.loss if left>travel.CHUNK else 1)
            self.moved=True
        if self.pos==self.target and not self.resting:
            self.resting=True
            self.at_rest=self.now
        # At rest nothing changes: jump to the end of the wait.
        self.now=end
        self.path.append((self.now,self.pos,self.target))
    def get_position(self):
        self.sleep(self.latency)    # a query is a serial round trip
        self.reads+=1
        return self.pos+(.022 if self.jitter and self.reads%2 else 0)
    def get_mode(self): return self.modes[-1]
    def set_mode(self,mode,*a): self.modes.append(mode)
    def set_position_profile(self,*a): self.profile=a
    def wait_for(self,*a):
        while self.pos!=self.target: self.sleep(.005)    # "RPos Success!" comes when the move is done
    def move_relative(self,x):
        self.calls.append(x)
        if self.moved and self.pos==self.target and not self.stuck:
            # A new command for an axis that has moved before and is standing still: it ran out of
            # queued travel before this command arrived.
            self.halts.append((self.now,self.now-self.at_rest))
        if len(self.calls)==self.drop: return
        times=2 if len(self.calls)==self.duplicate else 1
        part=.6 if len(self.calls)==self.short else 1
        self.target+=x*times*part
        if self.target!=self.pos: self.resting=False
    def stop(self):
        self.stops+=1
        self.target=self.pos
    def rests(self):
        """Standstill in the middle of a move, i.e. other than before it and after it."""
        return sum(1 for _,span in self.halts if span>=.05)
