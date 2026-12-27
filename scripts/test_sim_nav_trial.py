"""A paused simulator holds the action; real localization loss still cancels."""
import ast
from pathlib import Path
from types import SimpleNamespace as S
import pytest
import sim_nav_trial as trial


@pytest.mark.parametrize('status,advances,fresh,expected',[
 ('simulation_clock_paused',False,True,None),
 ('simulation_clock_paused',True,True,'localization_invalid_during_goal'),
 ('simulation_clock_paused',False,False,'localization_invalid_during_goal'),
 ('tracking_lost_restart_localization_required:measurement_stale',False,True,'localization_invalid_during_goal'),
 ('lio_fresh',False,True,'localization_invalid_during_goal'),
 ('simulation_clock_paused',False,True,'requested_cancel_test'),
 ('simulation_clock_paused','rollback',True,'clock_reset_during_goal'),
])
def test_actual_goal_loop_pause_and_loss(status,advances,fresh,expected):
    tree=ast.parse(Path(trial.__file__).read_text())
    main=next(x for x in tree.body if isinstance(x,ast.FunctionDef) and x.name=='main')
    loop=next(x for x in ast.walk(main) if isinstance(x,ast.While) and ast.unparse(x.test).startswith('not future.done()'))
    clock=[10.];ticks=[0];stamp=[1_000_000_000]
    node=S(localization_status=status,localization_status_at=10. if fresh else 0.,control='localization_not_ready',healthy=lambda:False)
    def wait(*args,**kwargs):
        clock[0]+=.2;ticks[0]+=1
        if advances:stamp[0]+= -100_000_000 if advances=='rollback' else 100_000_000
        if fresh:node.localization_status_at=clock[0]
    node.wait=wait;node.get_clock=lambda:S(now=lambda:S(nanoseconds=stamp[0]))
    namespace=dict(future=S(done=lambda:ticks[0]>=20),time=S(monotonic=lambda:clock[0]),
                   begin=10.,args=S(goal_timeout=10.,cancel_after=.7 if expected=='requested_cancel_test' else None),node=node,
                   invalid_since=None,previous_clock_ns=stamp[0])
    program=compile(ast.fix_missing_locations(ast.Module(body=[loop],type_ignores=[])),'<actual Nav2 goal loop>','exec')
    if expected:
        with pytest.raises(RuntimeError,match=expected):exec(program,namespace)
    else:
        exec(program,namespace)
        assert ticks[0]==20 and namespace['invalid_since'] is None
