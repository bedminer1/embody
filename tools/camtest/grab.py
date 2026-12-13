import sys, time, serial
port, out = sys.argv[1], sys.argv[2]
s = serial.Serial(port, 115200, timeout=1)
s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False  # reset board (IO0 high -> run)
buf = b""; end = time.time() + 20
while time.time() < end:
    buf += s.read(65536)
    if b"#ERR" in buf:
        print(buf[buf.index(b"#ERR"):].split(b"\n")[0].decode(errors="replace")); sys.exit(1)
    i = buf.find(b"#IMG ")
    if i >= 0 and b"\n" in buf[i:]:
        j = buf.index(b"\n", i); n = int(buf[i+5:j])
        if len(buf) >= j + 1 + n:
            open(out, "wb").write(buf[j+1:j+1+n])
            print(buf[:i].decode(errors="replace").strip().splitlines()[-1:], "saved", n, "bytes"); sys.exit(0)
print("timeout; got:", buf[:300]); sys.exit(1)
