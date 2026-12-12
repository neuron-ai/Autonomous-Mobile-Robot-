"""Pure dialogue policy. The task manager is the only workflow authority."""
import re
from .intents import norm, parse_table

PROMPTS = {'WAITING_FOR_TABLE':   'Hello team! Nia has arrived. Please load the food on the tray and tell me which table I should deliver it to.',
           'WAITING_FOR_LOAD': 'May I confirm that the tray is loaded and ready for table {table}?',
           'WAITING_FOR_PICKUP': 'Hi there! Your food has arrived. Please pick your food from the tray and let me know once you have collected it.'}
NEG = set('no not nope never dont didnt havent hasnt cant wait later nahi nahin nhi cannot before'.split())
YES = {'yes','yeah','yep','yes confirmed','confirm yes','yes i have','yes it is'}
LOAD = re.compile(r'(?:yes )?(?:the )?food (?:is |has been )?loaded(?: successfully)?|(?:yes )?i (?:have )?loaded (?:the )?food|(?:yes )?it is loaded|(?:yes )?loaded')
PICK = re.compile(r'(?:yes )?i (?:have )?(?:picked up|collected|received|taken) (?:the )?(?:food|order|it)|(?:yes )?i (?:have )?picked (?:it|the food) up|(?:yes )?(?:the )?food (?:is |has been )?collected')

def decide(state, text, tables):
    t = norm(text)
    if not t or '?' in text or set(t.split()) & NEG:
        return None
    if state == 'WAITING_FOR_TABLE':
        n = parse_table(text, bare_ok=True)
        return f'SET_TABLE {n}' if n in tables else None
    if state in ('WAITING_FOR_LOAD','WAITING_FOR_PICKUP'):
        pattern = LOAD if state == 'WAITING_FOR_LOAD' else PICK
        if t in YES or pattern.fullmatch(t):
            return 'FOOD_LOADED' if state == 'WAITING_FOR_LOAD' else 'FOOD_COLLECTED'
    return None

def build_graph(tables):
    from typing import TypedDict, Optional
    from langgraph.graph import StateGraph, START, END
    class State(TypedDict):
        state: str
        text: str
        command: Optional[str]
    graph = StateGraph(State)
    def classify(s):
        return {'command': decide(s['state'], s['text'], tables)}
    graph.add_node('classify', classify)
    graph.add_edge(START, 'classify'); graph.add_edge('classify', END)
    return graph.compile()
