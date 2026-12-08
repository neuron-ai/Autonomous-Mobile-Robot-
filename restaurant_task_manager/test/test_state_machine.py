from restaurant_task_manager.state_machine import StateMachine


def arrive(fsm, goal):
    assert fsm.navigation_result(goal + ' SUCCESS')


def test_complete_workflow():
    f = StateMachine()
    assert f.command('VOICE', 'GO_TO_KITCHEN') == (False, None)
    ok, kitchen = f.command('APP', 'GO_TO_KITCHEN')
    assert ok and kitchen.endswith(' KITCHEN')
    assert not f.command('APP', 'GO_TO_KITCHEN')[0]
    arrive(f, kitchen)
    assert f.state == 'WAITING_FOR_TABLE'
    assert not f.command('APP', 'SET_TABLE 99')[0]
    assert f.command('VOICE', 'SET_TABLE 1')[0]
    assert not f.command('APP', 'SET_TABLE 2')[0]
    ok, table = f.command('APP', 'FOOD_LOADED')
    assert ok and table.endswith(' TABLE_1')
    assert not f.navigation_result(kitchen + ' SUCCESS')
    assert not f.command('VOICE', 'FOOD_COLLECTED')[0]
    arrive(f, table)
    ok, home = f.command('VOICE', 'FOOD_COLLECTED')
    assert ok and home.endswith(' HOME_DOCK')
    arrive(f, home)
    assert f.state == 'IDLE' and f.table is None


def test_navigation_failure():
    f = StateMachine()
    _, goal = f.command('APP', 'GO_TO_KITCHEN')
    assert f.navigation_result(goal + ' FAILURE')
    assert f.state == 'ERROR'
    assert not f.command('APP', 'GO_TO_KITCHEN')[0]


def test_invalid_result():
    f = StateMachine()
    _, goal = f.command('APP', 'GO_TO_KITCHEN')
    assert not f.navigation_result(goal + ' UNKNOWN')
    assert not f.navigation_result('wrong KITCHEN SUCCESS')
    assert f.state == 'GOING_TO_KITCHEN'
