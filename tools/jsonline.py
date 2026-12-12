"""Send JSON-line commands to the device (debug mode) and print replies.
usage: python tools/jsonline.py PORT '{"cmd":"hello"}' ['{"cmd":"status"}' ...]"""
import sys, time, serial

port = sys.argv[1]
s = serial.Serial(port, 750000, timeout=0.1)
s.dtr = False; s.rts = False
time.sleep(0.3); s.reset_input_buffer()
for cmd in sys.argv[2:]:
    s.write(cmd.encode() + b"\n")
    end = time.time() + 6
    while time.time() < end:
        line = s.readline()
        if line.startswith(b"{"):
            print(line.decode(errors="replace").rstrip())
            break
