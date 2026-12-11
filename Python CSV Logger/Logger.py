import sys, time, subprocess, serial

PLOT_AFTER_RUN = True        # open the M1/M2 error chart when a run finishes

# ---------------------------------------------------------------------------
# Plot mode: `python this_script.py --plot <csv>` draws the chart and exits.
# The logger launches itself this way so the figure never blocks logging.
# ---------------------------------------------------------------------------
if len(sys.argv) > 2 and sys.argv[1] == "--plot":
    import numpy as np
    import matplotlib.pyplot as plt

    path = sys.argv[2]
    d = np.genfromtxt(path, delimiter=",", names=True)

    fig, ax = plt.subplots(figsize=(11, 5))
    ax.plot(d["idx_1"], d["e_1"], label="M1", linewidth=1)
    ax.plot(d["idx_1"], d["e_2"], label="M2", linewidth=1)
    ax.set_xlabel("Reference IDX point")
    ax.set_ylabel("Signed error (counts)")
    ax.set_title(f"M1 and M2 signed error - {path}")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    plt.show()
    sys.exit(0)

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"   # e.g. COM5, /dev/ttyACM0
BAUD = 230400

HEADER = ("t,shape,"
          "idx_1,ref_1,pos_1,e_1,P_1,I_1,D_1,FF_1,FA_1,u_1,"
          "idx_2,ref_2,pos_2,e_2,P_2,I_2,D_2,FF_2,FA_2,u_2")
NCOLS = HEADER.count(",") + 1

stamp = time.strftime("%Y%m%d_%H%M%S")
run_no = 0
f = None
rows = 0

def launch_plot(path):
    """Open the error chart in its own process so logging is not blocked."""
    kwargs = {}
    if sys.platform == "win32":
        kwargs["creationflags"] = subprocess.CREATE_NEW_PROCESS_GROUP
    else:
        kwargs["start_new_session"] = True      # survive Ctrl+C in the logger
    try:
        subprocess.Popen([sys.executable, __file__, "--plot", path], **kwargs)
    except Exception as exc:
        print(f"(could not open plot: {exc})")

def close_run():
    """Finish the current run's file, report rows, and open the chart."""
    global f, rows
    if f:
        name = f.name
        f.close()
        print(f"--- run {run_no} saved: {rows} rows -> {name}")
        if PLOT_AFTER_RUN and rows > 0:
            launch_plot(name)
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