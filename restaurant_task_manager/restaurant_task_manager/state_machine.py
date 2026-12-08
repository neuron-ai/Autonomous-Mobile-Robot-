from uuid import uuid4


class StateMachine:
    def __init__(self, table_numbers=(1, 2, 3)):
        self.state = 'IDLE'
        self.table = None
        self.tables = set(table_numbers)
        self.active_goal = None

    def _navigate(self, state, destination):
        self.state = state
        self.active_goal = (uuid4().hex, destination)
        return True, ' '.join(self.active_goal)

    def command(self, source, command):
        parts = command.strip().upper().split()
        if source not in ('APP', 'VOICE'):
            return False, None
        if self.state == 'IDLE' and source == 'APP' and parts == ['GO_TO_KITCHEN']:
            return self._navigate('GOING_TO_KITCHEN', 'KITCHEN')
        if self.state == 'WAITING_FOR_TABLE' and len(parts) == 2 and parts[0] == 'SET_TABLE':
            try:
                table = int(parts[1])
            except ValueError:
                return False, None
            if table not in self.tables:
                return False, None
            self.table = table
            self.state = 'WAITING_FOR_LOAD'
            return True, None
        if self.state == 'WAITING_FOR_LOAD' and parts == ['FOOD_LOADED']:
            return self._navigate('GOING_TO_TABLE', f'TABLE_{self.table}')
        if self.state == 'WAITING_FOR_PICKUP' and parts == ['FOOD_COLLECTED']:
            return self._navigate('RETURNING_HOME', 'HOME_DOCK')
        return False, None

    def navigation_result(self, message):
        parts = message.split()
        if len(parts) != 3 or tuple(parts[:2]) != self.active_goal:
            return False
        if parts[2] not in ('SUCCESS', 'FAILURE'):
            return False
        transitions = {'GOING_TO_KITCHEN': 'WAITING_FOR_TABLE',
                       'GOING_TO_TABLE': 'WAITING_FOR_PICKUP',
                       'RETURNING_HOME': 'IDLE'}
        if self.state not in transitions:
            return False
        self.active_goal = None
        self.state = transitions[self.state] if parts[2] == 'SUCCESS' else 'ERROR'
        if self.state == 'IDLE':
            self.table = None
        return True
