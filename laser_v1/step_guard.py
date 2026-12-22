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
        require(-81.4 < q <= 30 and abs(q-p) < step+.23, ('pitch',p,q))
        return q, (pos-origin)*d

    origin = m.get_position()
    expected = step*50
    q, travel = move(step*d,p)
    if abs(travel-expected) > .75:
        sleep(.2)
        q, confirmed = read()
        if step == .1 and abs(travel-10) <= .75 and abs(confirmed-10) <= .75:
            require(.055 < (q-p)*d < .31, 'inconsistent IMU')
            trace('correct',travel,confirmed,q)
            q, confirmed = move(-step*d,q)
        require(abs(confirmed-expected) <= .75, ('travel',confirmed))
    require(abs((q-p)*d-step)<.16, 'IMU mismatch')
    return q
