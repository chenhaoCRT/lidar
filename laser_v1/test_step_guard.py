from step_guard import advance
from unittest.mock import Mock
for d in (-1,1):
    for readings,expected,fail in [
        ([5],[5],False),([10,10,5],[5,-5],False),
        ([10,5],[5],False),([10,10,0],[5,-5],True),
        ([15,15],[5],True),([10,10],[5],True)]:
        m=Mock()
        m.get_position.side_effect=[0]+[d*x for x in readings]
        try:
            advance(m,Mock(side_effect=[d*x/50 for x in readings]),0,.1,d,
                    Mock(side_effect=[False,len(readings)==2]),Mock(),Mock())
            assert not fail
        except RuntimeError:
            assert fail
        assert [c.args[0] for c in m.move_relative.call_args_list]==[d*x for x in expected]
print('12 passed')
