"""Play the Feliz Navidad chorus hook on the Roomba's speaker."""
import time

from roomba.oi.roomba_control import Roomba

# MIDI note numbers
G, A, B, CS, D, E = 67, 69, 71, 73, 74, 76
FS = 66

# Note lengths in 64ths of a second
SHORT, BEAT, LONG = 13, 26, 52

# The Roomba holds at most 16 notes per song, so each line is its own song
LINES = [
    [(A, BEAT), (D, BEAT), (CS, BEAT), (D, BEAT), (B, LONG)],
    [(B, BEAT), (E, BEAT), (D, BEAT), (B, BEAT), (A, LONG)],
    [(A, BEAT), (D, BEAT), (CS, BEAT), (D, BEAT), (B, LONG)],
    [(G, SHORT), (G, SHORT), (G, BEAT), (G, BEAT), (G, BEAT),
     (FS, BEAT), (E, BEAT), (E, BEAT), (D, LONG)],
]

with Roomba('/dev/ttyUSB0') as r:
    r.safe()  # the speaker needs Safe or Full mode
    for number, notes in enumerate(LINES):
        r.song(number, notes)
        time.sleep(0.05)
    for number, notes in enumerate(LINES):
        r.play(number)
        # wait for this line to finish, or the next one is ignored
        time.sleep(sum(length for _, length in notes) / 64 + 0.05)
