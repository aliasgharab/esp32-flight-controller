"""Reset the board and print its serial log for N seconds (non-interactive idf.py monitor).

    python tools/capture.py [port] [seconds]
"""
import sys, time, serial

port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 15
with serial.Serial(port, 115200, timeout=0.2) as s:
    s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False  # EN pulse = reset
    end = time.time() + seconds
    while time.time() < end:
        line = s.readline()
        if line:
            print(line.decode(errors='replace').rstrip(), flush=True)
