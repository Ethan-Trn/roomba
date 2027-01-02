"""Drive the real Roomba with forward() and check the encoders.

Run from the repo root, with about 1 m of clear floor ahead:
    PYTHONPATH=src/roomba python3 src/roomba/test/demo_forward.py
"""
from roomba.oi.roomba_control import MM_PER_COUNT, Roomba


def move(r, distance, unit='mm'):
    before = r.encoders()
    travelled = r.forward(distance, unit)
    after = r.encoders()    # includes any coasting after the stop
    left, right = ((a - b + 32768) % 65536 - 32768 for a, b in zip(after, before))
    print(f'asked {distance} {unit}: forward() returned {travelled:.1f} mm')
    print(f'  left  {left} counts = {left * MM_PER_COUNT:.1f} mm')
    print(f'  right {right} counts = {right * MM_PER_COUNT:.1f} mm')


def main():
    with Roomba() as r:   # waits until you press Clean
        r.safe()
        try:
            move(r, 500)
            move(r, -500)
            move(r, 12, 'inch')
            move(r, -12, 'inch')
        finally:
            r.stop_moving()


if __name__ == '__main__':
    main()
