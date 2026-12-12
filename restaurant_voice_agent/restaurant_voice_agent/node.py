import os, queue, threading, time, json
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from . import audio
from .speaker import Speaker
from .dialogue import PROMPTS, build_graph

class NiaNode(Node):
    def __init__(self):
        super().__init__('restaurant_voice_agent')
        defaults={'status_topic':'/restaurant_test/status','command_topic':'/restaurant/voice_cmd','tables':'1','use_microphone':True,'use_tts':True,'use_llm':True,'tts_engine':'piper','tts_model':'~/.local/share/nia/voices/en_US-lessac-medium.onnx','tts_rate':140,'tts_length_scale':1.18,'alsa_device':'default','piper_executable':'piper','status_timeout':3.5,'config_file':'','test_input':False}
        for k,v in defaults.items(): self.declare_parameter(k,v)
        get=lambda k:self.get_parameter(k).value
        config=Path(get('config_file') or Path(get_package_share_directory('restaurant_voice_agent'))/'config/voice.env')
        for line in config.read_text().splitlines():
            if '=' in line and not line.lstrip().startswith('#'):
                k,_,v=line.partition('='); os.environ.setdefault(k.strip(),audio._clean_value(v))
        self.cfg=audio.Cfg(); self.tables=audio._tables(get('tables')); self.timeout=get('status_timeout')
        self.state='IDLE'; self.identity=None; self.epoch=0; self.last_status=0.; self.pending=False; self.lock=threading.RLock(); self.closed=False
        self.speaker=Speaker(get('tts_model'),get('tts_rate'),get('tts_length_scale'),get('use_tts'),get('tts_engine'),device=get('alsa_device'),piper=get('piper_executable'))
        self.graph=build_graph(self.tables); self.brain=audio.Brain(self.cfg); self.cfg.local_llm_on=get('use_llm') and self.cfg.local_llm_on
        self.inputs=queue.Queue(maxsize=8); self.outputs=queue.Queue(); self.ears=None
        self.pub=self.create_publisher(String,get('command_topic'),10)
        self.sub=self.create_subscription(String,get('status_topic'),self.status,10)
        if get('test_input'): self.test_sub=self.create_subscription(String,'~/test_text',lambda m:self.enqueue(m.data,self.capture_token()),10)
        self.create_timer(.1,self.tick)
        threading.Thread(target=self.worker,daemon=True).start()
        if get('use_microphone'): threading.Thread(target=self.load_audio,daemon=True).start()
        self.get_logger().info('NIA ready; waiting for Task Manager status. No navigation commands are published.')
    def capture_token(self):
        epoch=self.epoch
        if self.closed or self.pending or self.state not in PROMPTS or time.monotonic()-self.last_status>self.timeout or self.speaker.speaking(): return None
        return epoch if epoch==self.epoch else None
    def enqueue(self,text,token):
        if token is None or token!=self.capture_token(): return
        try: self.inputs.put_nowait((token,text,self.state))
        except queue.Full: pass
    def load_audio(self):
        try:
            ears=audio.Ears(self.cfg,self.speaker); ears.capture_token=self.capture_token; ears.on_text=self.enqueue; ears.load()
            with self.lock:
                if self.closed: return
                self.ears=ears; ears.start()
            self.get_logger().info('Microphone and Whisper ready')
        except Exception as e: self.get_logger().error(f'Audio startup failed: {e}')
        if not self.closed and self.cfg.local_llm_on: self.brain.load_in_background()
    def status(self,msg):
        raw=msg.data.strip()
        try:
            d=json.loads(raw)
        except ValueError: d=raw
        state=d.get('state') if isinstance(d,dict) else d
        if not isinstance(state,str): return
        identity=tuple(d.get(k) for k in ('task_id','interaction_id','table_number')) if isinstance(d,dict) else None
        with self.lock:
            self.last_status=time.monotonic()
            if state==self.state and identity==self.identity: return
            self.state=state; self.identity=identity; self.epoch+=1; self.pending=False; self.speaker.cancel()
            self.get_logger().info(f'Task Manager state: {state}')
            if state in PROMPTS: self.speaker.say(PROMPTS[state])
    def worker(self):
        while not self.closed:
            try: token,text,state=self.inputs.get(timeout=.2)
            except queue.Empty: continue
            if token!=self.capture_token(): continue
            try:
                command=self.graph.invoke({'state':state,'text':text,'command':None})['command']
                # LLM may help interpret ambiguity but cannot authorize physical movement.
                if command is None and state!='WAITING_FOR_TABLE' and self.cfg.local_llm_on:
                    label=self.brain.confirm(text,PROMPTS[state],state=='WAITING_FOR_LOAD')
                    if label=='NO': command='WAIT'
                self.outputs.put((token,command))
            except Exception as e: self.get_logger().error(f'Dialogue error: {e}')
    def tick(self):
        with self.lock:
            if self.state!='IDLE' and time.monotonic()-self.last_status>self.timeout:
                self.state='IDLE'; self.identity=None; self.epoch+=1; self.pending=False; self.speaker.cancel()
            while True:
                try: token,command=self.outputs.get_nowait()
                except queue.Empty: break
                if token!=self.capture_token(): continue
                if command=='WAIT':
                    self.speaker.say('Of course! Take your time. Please let me know when its ready.')
                elif command:
                    self.pending=True; self.pub.publish(String(data=command)); self.get_logger().info(f'VOICE -> {command}; waiting for manager status')
                else: self.speaker.say('Please say the table number.' if self.state=='WAITING_FOR_TABLE' else 'Please confirm clearly,   or say not yet.')
    def close(self):
        with self.lock:
            self.closed=True; self.epoch+=1; self.speaker.close()
            if self.ears: self.ears.stop()

def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=NiaNode(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node: node.close(); node.destroy_node()
        rclpy.try_shutdown()
