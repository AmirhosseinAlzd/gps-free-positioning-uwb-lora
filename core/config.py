# -*- coding: utf-8 -*-
"""Every number the system runs on, with where it comes from.

One file, shared by the simulator, the real server and (through protocol.h,
which repeats the radio and timing values) the firmware. When a value here and
a value in the thesis disagree, this file is wrong.
"""

# ------------------------------------------------------------------ radio plan
# Two LoRa channels, so the tag's own reports can never destroy the beacons it
# is trying to hear (thesis 3-3-6).
BEACON_FREQ_MHZ = 433.0          # gateways -> tag
REPORT_FREQ_MHZ = 434.5          # tag -> sink, and sink -> everyone (wake list)
SF, BW_KHZ, CR = 7, 125, 5       # SF7 / 125 kHz / 4-5
AIRTIME_S = 0.031                # one beacon, measured by the slope method (4-12-1)
REPORT_AIRTIME_S = 0.036         # a report carrying two ranges
WAKE_PREAMBLE_SYMBOLS = 110      # longer than the CAD period, verified in 4-12-2
WAKE_AIRTIME_S = 0.145           # 110-symbol preamble + the short payload
SENSITIVITY_DBM = -123.0         # SX1278 at SF7 / 125 kHz
FLOOR_DBM = -120                 # what the tag writes for a gateway it did not hear
CAPTURE_DB = 6.0                 # co-channel rejection at SF7: a beacon survives
                                 # a collision if it is this much stronger

# ------------------------------------------------------------------ channel
# Calibrated in chapter 4 and used for every LoRa number in section 4-11.
PLE = 2.7                        # path-loss exponent
P0_DBM = -45.0                   # received power at 1 m
SHADOW_DB = 3.0                  # log-normal shadowing
SHADOW_CORR = 0.18               # correlation length, fraction of the site side
MEAS_DB = 1.5                    # per-packet measurement noise
FIELD_N = 96                     # resolution of the shadowing field
SEED = 20260906                  # the seed of every thesis radio-map figure
WALL_DB = 12.0                   # one envelope crossing at 433 MHz (4-11-4)
WALL_SPREAD_DB = 3.0             # link-to-link spread of that loss
APERTURE_M = 3.0                 # the doorway ramp, +/- metres

# ------------------------------------------------------------------ timing
BEACON_PERIOD_S = 1.000          # each gateway's own clock; staggered below so
BEACON_STAGGER_S = 0.037         # that no two lock into a permanent collision
REPORT_PERIOD_OUT_S = 1.0        # f = v / sigma = 1.4 / 5   -> 0.28 Hz, use 1 Hz
REPORT_PERIOD_IN_S = 0.5         # indoors the tag batches ranging rounds...
UWB_ROUNDS_PER_REPORT = 5        # ...five per report, so fixes stay at 10 Hz
                                 # (f = 1.4 / 0.15 = 9.3 Hz) while the single
                                 # SX1278 is off 433.0 MHz far less: ten reports
                                 # a second would deafen it to ~86 % of beacons
REPORT_BASE_S = 0.025            # airtime of a report with no ranges...
REPORT_PER_RANGE_S = 0.005       # ...plus this per range it carries
CMD_PERIOD_S = 1.0               # the tag opens one downlink window a second
CMD_WINDOW_S = 0.200             # the sink answers in ~5 ms; 110-symbol preamble + payload
CAD_PERIOD_S = 0.100             # type-A anchors sniff the report channel this often
PARTNER_BOOT_S = 0.006           # anchor B, deep sleep -> DW1000 ready
UWB_START_S = 0.040              # DW1000 init + first ranging exchange
UWB_RATE_HZ = 10.0               # DS-TWR fixes per second
SAFETY_SLEEP_S = 5.0             # an anchor that hears no command sleeps on its own
RSSI_WINDOW_S = 2.5              # the server averages each gateway over this window

# ------------------------------------------------------------------ decisions
MARGIN_MIN = 0.05                # confidence margin: one cell above, two below
IO_HYST_DB = 3.0                 # indoor/outdoor hysteresis on method A
IO_CONFIRM = 3                   # reports that must agree before a state changes
ESCALATE_AFTER_S = 0.30          # how long a woken set gets before it is judged
MAX_ESCALATION = 2               # 0 = base set, 1 = + third candidate, 2 = neighbours
WALL_MARGIN_M = 0.6              # a solution this far outside its cell is inconsistent

# ------------------------------------------------------------------ UWB ranging
# sigma(d) of section 4-10-2 (square-root model), split into the white part the
# measurements show (2.5 cm) and a slowly varying multipath bias.
UWB_WHITE_CM = 2.5
UWB_BIAS_BETA_CM = 2.76          # cm per sqrt(m)
UWB_BIAS_TAU_S = 1.0             # how long a multipath bias persists
UWB_MAX_RANGE_M = 25.0           # beyond this a woken anchor does not answer
UWB_DROP = 0.03                  # fraction of exchanges that fail anyway

# ------------------------------------------------------------------ energy
# Currents measured at the battery on the assembled boards (table 4-9), in mA.
# "test" is the measurement firmware, which keeps the ESP32 awake; "prod" is
# the production firmware, which sleeps the CPU between events -- the thesis
# showed that half of the energy advantage depends on it (4-12-2).
V_BATTERY = 7.4                  # 2S Li-ion
BATTERY_MAH = 2600.0             # one 2S pack of 18650 cells

CURRENT_MA = {
    #  role            state              test     prod    source
    ("any",        "deep_sleep"):       (3.70,   3.70),  # measured floor of the board
    ("gateway",    "beacon_1hz"):       (25.0,   8.0),   # measured / floor + 3.5 mC per beacon
    ("anchor_a",   "cad_listen"):       (24.0,   4.5),   # measured / thesis 4-12-2
    ("anchor_a",   "ranging"):          (121.0,  121.0), # measured
    ("anchor_b",   "deep_sleep"):       (3.70,   3.70),  # measured
    ("anchor_b",   "ranging"):          (126.0,  126.0), # measured
    ("anchor_b",   "rx_idle"):          (145.0,  145.0), # measured, the always-on baseline
    ("tag",        "outdoor"):          (29.4,   29.4),  # measured: LoRa rx + 1 Hz reports
    ("tag",        "indoor"):           (150.0,  150.0), # measured: UWB + LoRa
    ("sink",       "rx"):               (31.0,   31.0),  # mains powered, not in the battery sum
}


def current(role, state, firmware="prod"):
    i = CURRENT_MA[(role, state)]
    return i[0] if firmware == "test" else i[1]
