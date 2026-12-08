"""Offline neural TTS with cancellable playback and explicit female fallback."""
import queue, subprocess, threading, time, tempfile, shutil
from pathlib import Path

class Speaker:
    def __init__(self, model, rate=140, length_scale=1.18, enabled=True, engine='piper', player='aplay', device='default', piper='piper'):
        self.model = str(Path(model).expanduser()); self.rate=rate; self.scale=length_scale
        self.enabled=enabled; self.engine=engine; self.player=player; self.device=device; self.piper=piper
        self.lock=threading.RLock(); self.q=queue.Queue(); self.generation=0; self.pending=0; self.proc=None; self.tail=0.; self.closed=False
        threading.Thread(target=self.run, daemon=True).start()
    def speaking(self):
        with self.lock: return self.pending>0 or time.monotonic()<self.tail
    def say(self, text):
        print('NIA: '+text, flush=True)
        if not self.enabled: return
        with self.lock:
            self.pending+=1; self.q.put((self.generation,text))
    def cancel(self):
        with self.lock:
            self.generation+=1; self.pending=0; self.tail=time.monotonic()+0.8
            if self.proc and self.proc.poll() is None: self.proc.terminate()
    def close(self):
        self.cancel(); self.closed=True; self.q.put(None)
    def execute(self, args, gen, text=None):
        with self.lock:
            if gen!=self.generation or self.closed: return False
            self.proc=subprocess.Popen(args, stdin=subprocess.PIPE if text is not None else subprocess.DEVNULL, stdout=subprocess.DEVNULL)
            proc=self.proc
        try: proc.communicate(input=(text+'\n').encode() if text is not None else None,timeout=40)
        except subprocess.TimeoutExpired: proc.kill(); proc.communicate(); raise
        finally:
            with self.lock:
                if self.proc is proc: self.proc=None
        with self.lock:
            if gen!=self.generation: return False
        if proc.returncode: raise RuntimeError(f'{args[0]} exited {proc.returncode}')
        return True
    def run(self):
        while True:
            item=self.q.get()
            if item is None: return
            gen,text=item
            try:
                with self.lock:
                    if gen!=self.generation: continue
                with tempfile.TemporaryDirectory() as tmp:
                    wav=str(Path(tmp)/'speech.wav'); ok=False
                    if self.engine=='piper':
                        try:
                            if not Path(self.model).is_file(): raise FileNotFoundError(self.model)
                            ok=self.execute([self.piper,'--model',self.model,'--output_file',wav,'--length_scale',str(self.scale)],gen,text)
                        except Exception as e: print(f'Piper unavailable: {e}; using female eSpeak fallback',flush=True)
                    if not ok:
                        exe=shutil.which('espeak-ng') or shutil.which('espeak')
                        if not exe: raise RuntimeError('Install espeak-ng')
                        ok=self.execute([exe,'-v','en-us+f3','-s',str(self.rate),'-p','50','-w',wav,text],gen)
                    if ok: self.execute([self.player,'-D',self.device,wav],gen)
            except Exception as e: print(f'TTS error: {e}',flush=True)
            finally:
                with self.lock:
                    if gen==self.generation:
                        self.pending=max(0,self.pending-1); self.tail=time.monotonic()+0.8
