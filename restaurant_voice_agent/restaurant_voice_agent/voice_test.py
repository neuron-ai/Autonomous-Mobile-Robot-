import argparse,time
from .speaker import Speaker

def main():
    p=argparse.ArgumentParser(); p.add_argument('--model',default='~/.local/share/nia/voices/en_US-lessac-medium.onnx'); p.add_argument('--engine',choices=['piper','espeak'],default='piper'); p.add_argument('--rate',type=int,default=140); p.add_argument('--length-scale',type=float,default=1.18); p.add_argument('--device',default='default'); p.add_argument('--piper',default='piper'); a=p.parse_args()
    s=Speaker(a.model,a.rate,a.length_scale,engine=a.engine,device=a.device,piper=a.piper)
    try:
        for text in ['Hello. I am Nia, your restaurant delivery assistant.','Which table should I deliver to?','Is the food loaded?','Please collect your food. Have you collected it?']:
            s.say(text)
            while s.speaking(): time.sleep(.1)
    finally: s.close()
