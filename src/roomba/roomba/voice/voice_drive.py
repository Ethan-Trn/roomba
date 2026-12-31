import json
import subprocess
import sys
from pathlib import Path
from roomba.oi.roomba_control import Roomba
import vosk

# Mic to record from. On the Pi: python3 voice_drive.py plughw:CARD=WEBCAM
device = sys.argv[1] if len(sys.argv) > 1 else "default"

#Set Up The Roomba
r = Roomba('/dev/ttyUSB0')
r.open()                  
r.full()                    # Full mode: cliff and wheel-drop stops are off
# The model folder lives in the home directory
model = vosk.Model(str(Path.home() / "vosk-model-small-en-us-0.15"))
rec = vosk.KaldiRecognizer(model, 16000)

# arecord sends raw 16 kHz mono audio to this script
mic = subprocess.Popen(
    ["arecord", "-q", "-D", device, "-f", "S16_LE", "-r", "16000", "-c", "1",
     "-t", "raw"],
    stdout=subprocess.PIPE)

print('Listening. Say "terminate" to stop.')
try:
    while data := mic.stdout.read(8000): 
        if rec.AcceptWaveform(data):
            text = json.loads(rec.Result())["text"]
            print(text)
            if "terminate" in text:
                break
            if "forward" in text:
                r.drive_direct(200, 200, duration=3)   
            if "back" in text:
                r.drive_direct(-200, -200, duration=3)   
finally:
    mic.terminate()
    r.beep()
    r.close()
