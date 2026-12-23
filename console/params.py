def validate(o):
    limits=dict(upper=(-80,30),lower=(-81,29),exposure=(5,150),gain=(0,200),delay=(25,250),threshold=(5,100),focal=(10,50),baseline=(50,200),offset=(-15,15),near=(300,10000))
    for k,(lo,hi) in limits.items():
        v=o.get(k)
        if type(v) not in (int,float) or not lo<=v<=hi: raise ValueError(k)
        if k in ('exposure','gain','delay','threshold') and int(v)!=v: raise ValueError(k)
    step=o.get('step')
    if o['upper']-o['lower']<1 or type(step) not in (int,float) or not .05<=step<=1: raise ValueError('范围/步长')
    return o
