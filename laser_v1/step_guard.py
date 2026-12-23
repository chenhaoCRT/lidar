def advance(m, sample, p, step, d, stopped, sleep, trace):
    def require(ok, why):
        if not ok:
            raise RuntimeError(why)

    def move(delta, pitch):
        require(-81.4 < pitch + delta <= 29.95, 'target boundary')
        require(not stopped(), 'operator stop')
        m.move_relative(round(delta * 50, 4))
        m.wait_for(lambda line: line.startswith('RPos Success!'), .4)
        sleep(.18)
        return read()

    def read():
        q = sample()
        pos = m.get_position()
        trace('position', pos, q)
        require(-81.4 < q <= 30 and abs(q-p) < 2*step+.18, ('pitch',p,q))
        return q, (pos-origin)*d

    origin = m.get_position()
    expected = step*50
    q, travel = move(step*d,p)
    if abs(travel-expected) > .75:
        sleep(.2)
        q, confirmed = read()
        if step in (.1,.2,.5) and abs(travel-2*expected) <= .75 and abs(confirmed-2*expected) <= .75:
            require(max(.055,2*step-.18) < (q-p)*d < 2*step+.12, 'inconsistent IMU')
            trace('correct',travel,confirmed,q)
            q, confirmed = move(-step*d,q)
            if abs(confirmed-expected)<=.75: trace('corrected',confirmed,q)
        require(abs(confirmed-expected) <= .75, ('travel',confirmed))
    require(abs((q-p)*d-step)<.16, 'IMU mismatch')
    return q
