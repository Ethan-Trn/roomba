"""Play We Wish You a Merry Christmas on the Roomba's speaker."""
import time

from roomba_control import Roomba

# MIDI note numbers
D, E, FS, G, A, B, C = 62, 64, 66, 67, 69, 71, 72

# Note lengths in 64ths of a second
SHORT, BEAT, LONG = 13, 26, 52

# The Roomba holds at most 16 notes per song, so each line is its own song
LINES = [
    [(D, BEAT), (G, BEAT), (G, SHORT), (A, SHORT), (G, SHORT), (FS, SHORT),
     (E, BEAT), (E, BEAT)],
    [(E, BEAT), (A, BEAT), (A, SHORT), (B, SHORT), (A, SHORT), (G, SHORT),
     (FS, BEAT), (D, BEAT)],
    [(D, BEAT), (B, BEAT), (B, SHORT), (C, SHORT), (B, SHORT), (A, SHORT),
     (G, BEAT), (E, BEAT)],
    [(D, SHORT), (D, SHORT), (E, BEAT), (A, BEAT), (FS, BEAT), (G, LONG)],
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
