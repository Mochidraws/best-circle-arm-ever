import sys, time, serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"   # e.g. COM5, /dev/ttyACM0
BAUD = 230400

HEADER = ("t,shape,"
          "ref_1,pos_1,e_1,P_1,I_1,D_1,FF_1,u_1,"
          "ref_2,pos_2,e_2,P_2,I_2,D_2,FF_2,u_2")
NCOLS = HEADER.count(",") + 1

fname = time.strftime("rig_log_%Y%m%d_%H%M%S.csv")

with serial.Serial(PORT, BAUD, timeout=1) as ser, open(fname, "w", newline="") as f:
    f.write(HEADER + "\n")
    print(f"Logging {PORT} -> {fname}  (Ctrl+C to stop)")
    try:
        while True:
            line = ser.readline().decode(errors="ignore").strip()
            if not line:
                continue
            print(line)                                 # show every line live
            if line.startswith("DATA,"):
                row = line[5:]
                if row.count(",") + 1 == NCOLS:         # skip partial/corrupt lines
                    f.write(row + "\n")
                    f.flush()
    except KeyboardInterrupt:
        print("Stopped.")