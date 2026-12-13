import socket, struct, sys, time, json
host = sys.argv[1]; out = sys.argv[2]
s = socket.create_connection((host, 8765), timeout=5)
def rd(n):
    b = b""
    while len(b) < n:
        c = s.recv(n - len(b))
        if not c: raise EOFError
        b += c
    return b
frames = 0; t0 = time.time(); tele = None; saved = False
while time.time() - t0 < 6:
    k, n = struct.unpack(">cI", rd(5)); p = rd(n)
    if k == b"T": tele = json.loads(p)
    elif k == b"V":
        frames += 1
        if frames == 5 and not saved: open(out, "wb").write(p); saved = True
print("video frames in 6s:", frames, "=", round(frames / 6, 1), "fps")
print("telemetry:", {k: tele[k] for k in ("rvr_connected", "tracks", "battery", "error", "sensors")})
