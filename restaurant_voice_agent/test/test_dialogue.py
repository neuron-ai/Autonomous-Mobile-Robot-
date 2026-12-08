import unittest
from restaurant_voice_agent.dialogue import decide
class TestDialogue(unittest.TestCase):
    def test_commands(self):
        for state,text,expected in [('WAITING_FOR_TABLE','Deliver to table one','SET_TABLE 1'),('WAITING_FOR_TABLE','table 2',None),('WAITING_FOR_LOAD','food is loaded','FOOD_LOADED'),('WAITING_FOR_LOAD','please load the food',None),('WAITING_FOR_LOAD','is the food loaded',None),('WAITING_FOR_LOAD','not yet',None),('WAITING_FOR_PICKUP','I picked up the food','FOOD_COLLECTED'),('WAITING_FOR_PICKUP','thanks',None),('WAITING_FOR_PICKUP','I have not picked up the food',None),('WAITING_FOR_PICKUP','I will collect the food',None),('WAITING_FOR_PICKUP','food is loaded',None),('GOING_TO_TABLE','yes',None),('IDLE','table one',None),('WAITING_FOR_LOAD','okay',None),('WAITING_FOR_LOAD','stop',None),('WAITING_FOR_LOAD','resume',None)]:
            with self.subTest(state=state,text=text): self.assertEqual(decide(state,text,{1}),expected)
