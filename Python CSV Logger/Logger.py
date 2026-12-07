import sys, time, serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"   # e.g. COM5, /dev/ttyACM0
BAUD = 230400

HEADER = ("t,shape,"
          "idx_1,ref_1,pos_1,e_1,P_1,I_1,D_1,FF_1,FA_1,u_1,"
          "idx_2,ref_2,pos_2,e_2,P_2,I_2,D_2,FF_2,FA_2,u_2")
NCOLS = HEADER.count(",") + 1

stamp = time.strftime("%Y%m%d_%H%M%S")
run_no = 0
f = None
rows = 0

def close_run():
    """Finish the current run's file and report how many rows it holds."""
    global f, rows
    if f:
        f.close()
        print(f"--- run {run_no} saved: {rows} rows -> {f.name}")
        f = None
        rows = 0

def open_run(shape):
    global f, run_no, rows
    run_no += 1
    name = f"rig_log_{stamp}_run{run_no}_shape{shape}.csv"
    f = open(name, "w", newline="")
    f.write(HEADER + "\n")
    rows = 0

with serial.Serial(PORT, BAUD, timeout=1) as ser:
    print(f"Logging {PORT}  (Ctrl+C to stop)")
    try:
        while True:
            line = ser.readline().decode(errors="ignore").strip()
            if not line:
                continue
            print(line)                                 # show every line live

            if line.startswith("DATA,"):
                row = line[5:]
                if row.count(",") + 1 != NCOLS:         # skip partial/corrupt lines
                    continue
                if f is None:                           # first DATA line of a new dump
                    open_run(row.split(",")[1])         # shape is column 2
                f.write(row + "\n")
                f.flush()
                rows += 1
            else:
                close_run()                             # any other line ends the dump
    except KeyboardInterrupt:
        close_run()
        print("Stopped.")