import sys, os, time, struct, bisect, re, subprocess
from dataclasses import dataclass
import numpy as np
import serial
from serial.tools import list_ports
from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg
N = 128
NBINS = 65
# UART protocol v2:
#   SYNC (2 bytes) + TYPE (1 byte) + payload
SYNC = b"\xA5\x5A"
PKT_CONFIG = 0x01
PKT_SPECTRUM = 0x02
PKT_STATS = 0x03
PROTOCOL_VERSION = 1
# Config payload:
# version:u8, resolution_bits:u8, coding:u8, reserved:u8,
# v_min_uv:i32, v_max_uv:i32, code_min:i32, code_max:i32,
# gain_ppm:i32, offset_uv:i32
CONFIG_STRUCT = struct.Struct("<BBBBiiiiii")
CONFIG_PACKET_LEN = 3 + CONFIG_STRUCT.size
# Spectrum payload:
# frame_id:u32, fs_hz:u32, 65 magnitudes:u16
SPECTRUM_STRUCT = struct.Struct("<II65H")
SPECTRUM_PACKET_LEN = 3 + SPECTRUM_STRUCT.size
# 8-bit ADC: the PSoC sends the 65 magnitudes as one byte each (76-byte packet)
# instead of two (141 bytes), which nearly halves the UART load.
PKT_SPECTRUM8 = 0x04
SPECTRUM8_STRUCT = struct.Struct("<II65B")
SPECTRUM8_PACKET_LEN = 3 + SPECTRUM8_STRUCT.size
# 12-bit ADC: two 12-bit magnitudes in 3 bytes (a[7:0]; b[3:0]<<4 | a[11:8]; b[11:4]),
# 32 pairs + the last bin alone (a[7:0], a[11:8]) = 98 bytes (109-byte packet, not 141).
PKT_SPECTRUM12 = 0x05
SPECTRUM12_STRUCT = struct.Struct("<II98B")
SPECTRUM12_PACKET_LEN = 3 + SPECTRUM12_STRUCT.size
# 10-bit ADC: four 10-bit magnitudes in 5 bytes (a 40-bit little-endian stream),
# 16 groups + the last bin alone (a[7:0], a[9:8]) = 82 bytes (93-byte packet).
PKT_SPECTRUM10 = 0x06
SPECTRUM10_STRUCT = struct.Struct("<II82B")
SPECTRUM10_PACKET_LEN = 3 + SPECTRUM10_STRUCT.size
def unpack_10bit(data):
    """82 packed bytes -> 65 magnitudes (see the packing above)."""
    raw = np.frombuffer(bytes(data), dtype=np.uint8).astype(np.int32)
    g = raw[:80].reshape(-1, 5)
    out = np.empty(NBINS, dtype=float)
    out[0:64:4] = g[:, 0] | ((g[:, 1] & 0x03) << 8)
    out[1:64:4] = (g[:, 1] >> 2) | ((g[:, 2] & 0x0F) << 6)
    out[2:64:4] = (g[:, 2] >> 4) | ((g[:, 3] & 0x3F) << 4)
    out[3:64:4] = (g[:, 3] >> 6) | (g[:, 4] << 2)
    out[64] = raw[80] | ((raw[81] & 0x03) << 8)
    return out
def unpack_12bit(data):
    """98 packed bytes -> 65 magnitudes (see the packing above)."""
    raw = np.frombuffer(bytes(data), dtype=np.uint8).astype(np.int32)
    trip = raw[:96].reshape(-1, 3)
    out = np.empty(NBINS, dtype=float)
    out[0:64:2] = trip[:, 0] | ((trip[:, 1] & 0x0F) << 8)
    out[1:64:2] = (trip[:, 1] >> 4) | (trip[:, 2] << 4)
    out[64] = raw[96] | ((raw[97] & 0x0F) << 8)
    return out
# Statistics payload (sent by the PSoC once per second):
# spectrum_rate_hz:u32  (complete spectra generated per second, measured on the PSoC)
STATS_STRUCT = struct.Struct("<II")      # spectrum rate, measured sample rate
STATS_PACKET_LEN = 3 + STATS_STRUCT.size
CODING_NAMES = {
    0: "Unsigned straight binary",
    1: "Offset binary",
    2: "Two's complement",
}
# FFT window options: (display name, firmware id for "SET_WIN,<id>", note).
# The ids must match WINDOW_* in spectrum.h on the PSoC.
WIN_RECT, WIN_HANN, WIN_HAMMING, WIN_BLACKMAN, WIN_FLATTOP = 0, 1, 2, 3, 4
WINDOW_OPTIONS = [
    ("Flat Top", WIN_FLATTOP,
     "Best amplitude accuracy (<2% error at any frequency); widest peak."),
    ("Blackman", WIN_BLACKMAN,
     "Lowest sidelobe leakage; amplitude error up to 12% off-bin."),
    ("Hanning", WIN_HANN,
     "Balanced default; amplitude error up to 15% off-bin."),
    ("Hamming", WIN_HAMMING,
     "Peak narrower than Hanning; error up to 19% off-bin."),
    ("Rectangle", WIN_RECT,
     "Narrowest peak. Heavy leakage; error up to 37% off-bin."),
]
# One-line versions shown next to the window selector.
WINDOW_SHORT = {
    WIN_FLATTOP: "Best amplitude accuracy; widest peak.",
    WIN_BLACKMAN: "Lowest leakage; up to 12% error off-bin.",
    WIN_HANN: "Balanced default; up to 15% error.",
    WIN_HAMMING: "Narrower than Hanning; up to 19% error.",
    WIN_RECT: "Narrowest peak; heavy leakage, up to 37% error.",
}
DEFAULT_WINDOW_ID = WIN_RECT     # default in all DC modes (keep equal to the firmware default)
# "Frames to display": the graph is drawn for 1 of every N frames that reach the PC
# (N = 1 means every frame). The spin box only offers the values below. Each theme has
# its own default (DISPLAY_EVERY_DEFAULT, defined after the themes). When the TX
# decimation changes, the selected option follows it so the graph keeps its pace, see
# MainWindow.sync_display_option().
# Simulation: the simulator ticks like the frames would arrive from the PSoC at the
# simulated Fs (Fs / 128 per second) and shows 1 in N of them. Default: the option that
# gives about 30 redraws per second at the simulated Fs.
DISPLAY_EVERY_OPTIONS = [1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20, 25, 30, 40, 50]
MAX_PLOT_FPS = 60      # safety: a redraw is skipped if the previous one is less than 0.5 / this ago
# "Top peaks" shows the AVERAGE of this many frames and is refreshed once per
# block of this many frames.
PEAK_AVERAGE_FRAMES = 60
# Amplitude correction (PSoC data only, always on): every AC bin is multiplied by
# PEAK_BOOST (+3 %), so the peaks, their skirts, the harmonics (also weak ones) and
# the floor between them are all scaled alike. A threshold (only bins above a fraction
# of the strongest bin) would leave a 3 % step in the skirt of a peak where a bin falls
# below it, and would boost a weak harmonic one time and not the next. The 0 Hz (DC)
# bin is never boosted. To boost only the strong bins again, set a threshold here
# (e.g. PEAK_BOOST_THRESHOLD = 0.02 and PEAK_BOOST_MIN_COUNTS = 8).
PEAK_BOOST = 1.02
PEAK_BOOST_THRESHOLD = 0.0
PEAK_BOOST_MIN_COUNTS = 0
# Amplitude correction box: the boost (in %) is chosen in the GUI, 0 to +10 % in steps
# of 0.5 %, and takes effect with "Apply". With the measurement switched on and
# "Amplitude" selected, the boost goes to a default that depends on the signal:
# 7 % for a sine, 2 % for a triangle or a square wave (DC keeps the current setting:
# bin 0 is never boosted).
AMP_CORR_MAX_PCT = 10.0
AMP_CORR_STEP_PCT = 0.5
AMP_CORR_DEFAULT_PCT = 2.0       # = PEAK_BOOST above
AMP_CORR_BY_SIGNAL = {"Sin": 7.0, "Tri": 2.0, "Sqr": 2.0}
def set_peak_boost_pct(pct):
    """Change the boost used by boost_peaks() (and so by the accuracy estimate)."""
    global PEAK_BOOST
    PEAK_BOOST = 1.0 + float(pct) / 100.0
# FFT input / DC handling, chosen at run time in the GUI ("Apply Mode") and
# sent to the PSoC as "SET_DCMODE,<id>". Mode 2 is the original behaviour.
DC_MODE_RAW, DC_MODE_MIDPOINT, DC_MODE_MEAN, DC_MODE_MEAN_AC = 1, 2, 3, 4
DC_MODES = [
    (DC_MODE_RAW, "1. Raw ADC", "No subtraction",
     "Observe the absolute ADC DC level along with the spectrum"),
    (DC_MODE_MIDPOINT, "2. Midpoint subtraction", "Subtract the ADC midpoint (2048 at 12 bits)",
     "Observe the signal relative to the ADC's midpoint"),
    (DC_MODE_MEAN, "3. Mean subtraction", "Subtract the block average",
     "Obtain a cleaner AC spectrum with minimal DC leakage; bin 0 shows the absolute DC level"),
    (DC_MODE_MEAN_AC, "4. Mean subtraction (no DC)",
     "Subtract the block average, DC not added back to bin 0",
     "AC-only spectrum: the DC is removed completely, bin 0 is about 0"),
]
DEFAULT_DC_MODE = DC_MODE_RAW
# Sampling frequency: sent to the PSoC as "SET_FS,<hz>" on Connect and on
# "Apply Fs". The firmware chooses SAMPLE_RATE_HZ and FS_CAL_PPM itself.
# TX decimation: the PSoC sends only every Nth spectrum ("SET_DEC,<n>", also
# sent on Connect). PEAK_AVERAGE_FRAMES is for N = 1; with N > 1 it is scaled so
# that the "Top peaks" are refreshed at the same pace in time, and the graph
# redraw follows the "Frames to display" setting, see MainWindow.plot_update_frames()
# and MainWindow.peak_average_frames().
DEFAULT_TX_DEC = 1
TX_DEC_MAX = 255                  # keep equal to TX_DECIMATION_MAX in main.c
PEAK_AVERAGE_MIN_FRAMES = 50     # never average fewer frames than this
DEFAULT_FS_HZ = 64000
# ADC configuration: the resolution is chosen in the "ADC configuration" box and sent
# to the PSoC as "SET_ADC,<bits>" on Connect and on "Apply ADC". Single-ended (0 to
# 2.048 V) or differential (-1.024 to +1.024 V) input cannot be switched by software:
# it is set in the ADC settings of the PSoC schematic. The PSoC reports it in its
# configuration packet and the (greyed) "Input" box shows what it reported.
ADC_BITS_OPTIONS = [8, 10, 12]
DEFAULT_ADC_BITS = 12
ADC_INPUT_OPTIONS = [("se", "Single-ended"), ("diff", "Differential")]
# Fs limits. Keep equal to main.c. Measured on the board: every ADC has to be triggered
# at least (bits + 8) ADC clocks apart to follow reliably (an ADC ignores a trigger that
# comes too soon after it finished and then converts only every second trigger: half the
# real sample rate, tones appear at double their frequency). With the 18 MHz ADC clock:
# 12 bit 1.8 MHz, 10 bit 2.0 MHz, 8 bit 2.25 MHz. Triggers exactly (bits + 6) clocks apart
# (12 bit 2.0 MHz, 10 bit 2.25 MHz, 8 bit 2.571 MHz) also worked, everything between failed:
# they stay selectable (ADC_ALLOW_EXACT_RATE, = ADC_ALLOW_EXACT_RATE in main.c).
FS_CLK_HZ = 72000000                 # Sample_Clk source (PLL_OUT)
ADC_CLK_HZ = 18000000                # clock of each ADC
ADC_CONVERSION_CYCLES = 6            # one conversion = bits + 6 ADC clock cycles
ADC_RELIABLE_CYCLES = 8              # reliable trigger spacing = bits + 8 ADC clock cycles
ADC_ALLOW_EXACT_RATE = True
FS_MIN_HZ = FS_CLK_HZ // 65535 + 1   # = FS_MIN_HZ in main.c
def adc_divider_for(cycles):
    """Sample_Clk divider N for which each ADC is triggered `cycles` ADC clocks apart
    (each ADC is triggered every 2 N Sample_Clk cycles)."""
    return -(-cycles * FS_CLK_HZ // (2 * ADC_CLK_HZ))
def build_supported_fs(bits):
    """The Fs values the PSoC can really produce at this resolution: round(72 MHz / N)
    for the Sample_Clk divider N that the ADCs follow (same rule as main.c): N from the
    reliable trigger spacing upwards, plus the exact-conversion-time divider. Sorted,
    no duplicates."""
    dividers = set(range(max(2, adc_divider_for(bits + ADC_RELIABLE_CYCLES)), 65536))
    if ADC_ALLOW_EXACT_RATE:
        dividers.add(adc_divider_for(bits + ADC_CONVERSION_CYCLES))
    fs = {(FS_CLK_HZ + n // 2) // n for n in dividers}
    return sorted(f for f in fs if f >= FS_MIN_HZ)
SUPPORTED_FS = build_supported_fs(DEFAULT_ADC_BITS)
FS_MAX_HZ = SUPPORTED_FS[-1]          # maximum Fs at the current resolution
def set_supported_fs(bits):
    """Switch the Fs table and FS_MAX_HZ to another ADC resolution."""
    global SUPPORTED_FS, FS_MAX_HZ
    SUPPORTED_FS = build_supported_fs(bits)
    FS_MAX_HZ = SUPPORTED_FS[-1]
def nearest_supported_fs(hz):
    """Nearest supported Fs (below the minimum -> FS_MIN_HZ, above the maximum -> FS_MAX_HZ)."""
    i = bisect.bisect_left(SUPPORTED_FS, hz)
    if i <= 0:
        return SUPPORTED_FS[0]
    if i >= len(SUPPORTED_FS):
        return SUPPORTED_FS[-1]
    lo, hi = SUPPORTED_FS[i - 1], SUPPORTED_FS[i]
    return lo if (hz - lo) < (hi - hz) else hi
FS_VERIFY_FRAMES = 40    # frames to wait for the PSoC to report the new Fs
# Digital low pass on the PSoC (spectrum.c). Its -3 dB point is EXACTLY the
# cutoff chosen in the GUI. Slope options are in dB/decade: 20/40/60/80/100 are
# Butterworth orders 1..5.

LPF_SLOPES = (20, 40, 60, 80, 100)
LPF_DEFAULT_SLOPE = 20
LPF_MIN_HZ = 1
# The 0 dB (gain 1) level of the low-pass response drawn over the spectrum is
# ADC_MID_COUNT (half of the ADC code span, e.g. 2048 for 12 bits), see
# MainWindow.adc_mid_counts().
def lpf_gain(f, fs, fc, slope):
    """Magnitude response of the PSoC low pass (1.0 = unity gain at DC).
    Exactly 1/sqrt(2) (-3 dB) at f = fc for every slope."""
    f = np.asarray(f, dtype=float)
    with np.errstate(over="ignore", divide="ignore", invalid="ignore"):
        x = np.tan(np.pi * f / fs) / np.tan(np.pi * fc / fs)
        order = max(1, int(slope) // 20)
        g2 = 1.0 / (1.0 + x ** (2 * order))
        g = np.sqrt(g2)
    return np.nan_to_num(g, nan=0.0)
def boost_peaks(mags):
    """Return a copy of `mags` (ADC counts) with the high bins boosted by PEAK_BOOST."""
    m = np.array(mags, dtype=float)
    ac = m[1:]                       # view: bin 0 (DC) is left alone
    if ac.size:
        top = float(ac.max())
        if top > 0.0:
            ac[ac >= max(PEAK_BOOST_THRESHOLD * top, PEAK_BOOST_MIN_COUNTS)] *= PEAK_BOOST
    return m
def window_coeffs(win_id):
    """Float version of the PSoC windows (symmetric, N-1 denominator)."""
    a = 2.0 * np.pi * np.arange(N) / (N - 1)
    if win_id == WIN_RECT:
        return np.ones(N)
    if win_id == WIN_HAMMING:
        return 0.54 - 0.46 * np.cos(a)
    if win_id == WIN_BLACKMAN:
        return 0.42 - 0.5 * np.cos(a) + 0.08 * np.cos(2 * a)
    if win_id == WIN_FLATTOP:
        return (0.21557895 - 0.41663158 * np.cos(a) + 0.277263158 * np.cos(2 * a)
                - 0.083578947 * np.cos(3 * a) + 0.006947368 * np.cos(4 * a))
    return 0.5 - 0.5 * np.cos(a)  # Hann
@dataclass
class ADCConfig:
    resolution_bits: int
    coding: int
    v_min_uv: int
    v_max_uv: int
    code_min: int
    code_max: int
    gain_ppm: int = 1_000_000
    offset_uv: int = 0
    @property
    def volts_per_code(self):
        code_span = self.code_max - self.code_min
        if code_span <= 0:
            return None
        nominal = (self.v_max_uv - self.v_min_uv) / 1_000_000.0 / code_span
        return nominal * (self.gain_ppm / 1_000_000.0)
@dataclass
class Frame:
    frame_id: int
    fs_hz: int
    magnitudes: np.ndarray
class PacketParser:
    """Parser for v2 typed packets; configuration is sent once at startup."""
    def __init__(self):
        self.buf = bytearray()
    def feed(self, data):
        self.buf.extend(data)
        events = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                keep = 1 if self.buf.endswith(SYNC[:1]) else 0
                if len(self.buf) > keep:
                    del self.buf[:len(self.buf)-keep]
                break
            if i:
                del self.buf[:i]
            if len(self.buf) < 3:
                break
            packet_type = self.buf[2]
            if packet_type == PKT_CONFIG:
                packet_len = CONFIG_PACKET_LEN
            elif packet_type == PKT_SPECTRUM:
                packet_len = SPECTRUM_PACKET_LEN
            elif packet_type == PKT_SPECTRUM8:
                packet_len = SPECTRUM8_PACKET_LEN
            elif packet_type == PKT_SPECTRUM12:
                packet_len = SPECTRUM12_PACKET_LEN
            elif packet_type == PKT_SPECTRUM10:
                packet_len = SPECTRUM10_PACKET_LEN
            elif packet_type == PKT_STATS:
                packet_len = STATS_PACKET_LEN
            else:
                # Unknown type: discard one byte and resynchronise.
                del self.buf[0]
                continue
            if len(self.buf) < packet_len:
                break
            packet = bytes(self.buf[:packet_len])
            payload = packet[3:]
            if packet_type == PKT_CONFIG:
                values = CONFIG_STRUCT.unpack(payload)
                version, bits, coding, _reserved, vmin, vmax, cmin, cmax, gain, offset = values
                if (version == PROTOCOL_VERSION and 1 <= bits <= 32
                        and coding in CODING_NAMES and vmax > vmin
                        and cmax > cmin and gain > 0):
                    events.append(("config", ADCConfig(
                        bits, coding, vmin, vmax, cmin, cmax, gain, offset
                    )))
            elif packet_type == PKT_STATS:
                rate_hz, measured_hz = STATS_STRUCT.unpack(payload)
                events.append(("rate", int(rate_hz)))
                events.append(("sample_rate", int(measured_hz)))
            else:
                if packet_type == PKT_SPECTRUM12:
                    unpacked = SPECTRUM12_STRUCT.unpack(payload)
                    mags = unpack_12bit(unpacked[2:])
                elif packet_type == PKT_SPECTRUM10:
                    unpacked = SPECTRUM10_STRUCT.unpack(payload)
                    mags = unpack_10bit(unpacked[2:])
                elif packet_type == PKT_SPECTRUM8:
                    unpacked = SPECTRUM8_STRUCT.unpack(payload)
                    mags = np.asarray(unpacked[2:], dtype=float)
                else:
                    unpacked = SPECTRUM_STRUCT.unpack(payload)
                    mags = np.asarray(unpacked[2:], dtype=float)
                frame_id, fs_hz = unpacked[:2]
                if fs_hz > 0:
                    events.append(("frame", Frame(frame_id, fs_hz, mags)))
            del self.buf[:packet_len]
        return events
class SerialReader(QtCore.QThread):
    event = QtCore.pyqtSignal(object)
    status = QtCore.pyqtSignal(str)
    error = QtCore.pyqtSignal(str)
    connected = QtCore.pyqtSignal(bool)
    def __init__(self, port, baud, window_id=DEFAULT_WINDOW_ID, lpf_hz=0,
                 fs_hz=DEFAULT_FS_HZ, dc_mode=DEFAULT_DC_MODE,
                 tx_dec=DEFAULT_TX_DEC, adc_bits=DEFAULT_ADC_BITS):
        super().__init__()
        self.port, self.baud = port, baud
        self.window_id = window_id
        self.lpf_hz = lpf_hz   # 0 = low pass disabled
        self.fs_hz = int(fs_hz)    # sent as SET_FS before START
        self.dc_mode = int(dc_mode)  # sent as SET_DCMODE before START
        self.tx_dec = int(tx_dec)    # sent as SET_DEC before START
        self.adc_bits = int(adc_bits)            # sent as SET_ADC before START
        self.stop_flag = False
        self.ser = None
        self.parser = PacketParser()
    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
            # Some USB-UART bridges reset the target when the port opens.
            time.sleep(0.5)
            self.begin_stream()
            self.connected.emit(True)
            self.status.emit(f"Port open: {self.port} @ {self.baud}; waiting for ADC configuration...")
            got_config = False
            tries = 1
            last_try = time.perf_counter()
            while not self.stop_flag:
                data = self.ser.read(512)
                if data:
                    for event in self.parser.feed(data):
                        if event[0] == "config":
                            got_config = True
                        self.event.emit(event)
                # The PSoC sends its ADC configuration once per START. If it
                # never arrived (lost byte, board still busy), start again.
                if (not got_config and tries < 3
                        and time.perf_counter() - last_try > 1.5):
                    tries += 1
                    last_try = time.perf_counter()
                    self.status.emit(f"No ADC configuration yet; sending START again ({tries}/3)...")
                    self.begin_stream()
        except Exception as exc:
            self.error.emit(str(exc))
        finally:
            self.connected.emit(False)
            if self.ser and self.ser.is_open:
                self.ser.close()
    def begin_stream(self):
        """Put the PSoC in a known state, then start streaming.
        The firmware only sends the ADC configuration packet on START, and
        restarts cleanly if it is still streaming from an earlier session.
        STOP first + discarding old bytes guarantees the configuration
        packet is the first thing the parser sees."""
        self.ser.write(b"STOP\n")
        self.ser.flush()
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.parser.buf.clear()
        # ADC resolution and range first: the Fs limit and the packet size depend
        # on them. The PSoC answers with the real configuration on START.
        self.ser.write(f"SET_ADC,{self.adc_bits}\n".encode("ascii"))
        self.ser.flush(); time.sleep(0.05)
        # Select the FFT window before streaming starts so that the
        # first spectrum already uses the window chosen in the GUI.
        # Small pauses keep the PSoC's 64-byte command queue from overflowing.
        self.ser.write(f"SET_WIN,{self.window_id}\n".encode("ascii"))
        self.ser.flush(); time.sleep(0.02)
        # Make the PSoC low pass match what the GUI shows.
        self.ser.write(f"SET_LPF,{self.lpf_hz}\n".encode("ascii"))
        self.ser.flush(); time.sleep(0.02)
        # DC mode (1 raw ADC, 2 midpoint subtraction, 3 mean subtraction).
        self.ser.write(f"SET_DCMODE,{self.dc_mode}\n".encode("ascii"))
        self.ser.flush(); time.sleep(0.02)
        # Send only every Nth spectrum to the PC.
        self.ser.write(f"SET_DEC,{self.tx_dec}\n".encode("ascii"))
        self.ser.flush(); time.sleep(0.02)
        # Sampling frequency: the PSoC derives SAMPLE_RATE_HZ / FS_CAL_PPM.
        self.ser.write(f"SET_FS,{self.fs_hz}\n".encode("ascii"))
        self.ser.flush(); time.sleep(0.02)
        self.ser.write(b"START\n")
        self.ser.flush()
    def command(self, text):
        if self.ser and self.ser.is_open:
            self.ser.write((text.strip() + "\n").encode("ascii"))
            self.ser.flush()
    def stop(self):
        self.stop_flag = True
        self.wait(1200)
class ArrowStyle(QtWidgets.QProxyStyle):
    def __init__(self, base_style="Fusion"):
        super().__init__(base_style)
    def drawPrimitive(self, element, option, painter, widget=None):
        # Handle both dropdown arrows and spin-box arrows
        arrow_elements = (
            QtWidgets.QStyle.PE_IndicatorArrowDown,
            QtWidgets.QStyle.PE_IndicatorArrowUp,
            QtWidgets.QStyle.PE_IndicatorSpinUp,
            QtWidgets.QStyle.PE_IndicatorSpinDown
        )
        if element in arrow_elements:
            painter.save()
            painter.setRenderHint(QtGui.QPainter.Antialiasing)
            rect = option.rect
            cx = rect.center().x()
            cy = rect.center().y()
            # Identify upward-pointing arrows
            is_up = element in (
                QtWidgets.QStyle.PE_IndicatorArrowUp,
                QtWidgets.QStyle.PE_IndicatorSpinUp
            )
            points = QtGui.QPolygon()
            if is_up:
                points << QtCore.QPoint(cx - 4, cy + 2)
                points << QtCore.QPoint(cx + 4, cy + 2)
                points << QtCore.QPoint(cx, cy - 3)
            else:
                points << QtCore.QPoint(cx - 4, cy - 2)
                points << QtCore.QPoint(cx + 4, cy - 2)
                points << QtCore.QPoint(cx, cy + 3)
            # Draw the arrow (dimmed when the widget is disabled)
            painter.setPen(QtCore.Qt.NoPen)
            on = bool(option.state & QtWidgets.QStyle.State_Enabled)
            painter.setBrush(QtGui.QColor("#E6F4FF" if on else "#5D6E82"))
            painter.drawPolygon(points)
            painter.restore()
            return
        # Let Fusion handle all other drawing elements
        super().drawPrimitive(element, option, painter, widget)
class ArrowComboBox(QtWidgets.QComboBox):
    def paintEvent(self, event):
        super().paintEvent(event)
        opt = QtWidgets.QStyleOptionComboBox()
        opt.initFrom(self)
        rect = self.style().subControlRect(
            QtWidgets.QStyle.CC_ComboBox,
            opt,
            QtWidgets.QStyle.SC_ComboBoxArrow,
            self
        )
        self.draw_arrow(rect, False)
    def draw_arrow(self, rect, up):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        cx = rect.center().x()
        cy = rect.center().y()
        if up:
            points = [
                QtCore.QPoint(cx - 4, cy + 2),
                QtCore.QPoint(cx + 4, cy + 2),
                QtCore.QPoint(cx, cy - 3)
            ]
        else:
            points = [
                QtCore.QPoint(cx - 4, cy - 2),
                QtCore.QPoint(cx + 4, cy - 2),
                QtCore.QPoint(cx, cy + 3)
            ]
        painter.setPen(QtCore.Qt.NoPen)
        dark = bool(self.property("arrowDark"))
        painter.setBrush(QtGui.QColor(("#000000" if dark else "#E6F4FF") if self.isEnabled() else "#5D6E82"))
        painter.drawPolygon(QtGui.QPolygon(points))
class ArrowSpinBox(QtWidgets.QSpinBox):
    def paintEvent(self, event):
        super().paintEvent(event)
        self.draw_spin_arrows()
    def draw_spin_arrows(self):
        opt = QtWidgets.QStyleOptionSpinBox()
        opt.initFrom(self)
        opt.buttonSymbols = self.buttonSymbols()
        opt.frame = self.hasFrame()
        style = self.style()
        up_rect = style.subControlRect(
            QtWidgets.QStyle.CC_SpinBox, opt,
            QtWidgets.QStyle.SC_SpinBoxUp, self
        )
        down_rect = style.subControlRect(
            QtWidgets.QStyle.CC_SpinBox, opt,
            QtWidgets.QStyle.SC_SpinBoxDown, self
        )
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor("#E6F4FF" if self.isEnabled() else "#5D6E82"))
        for rect, up in ((up_rect, True), (down_rect, False)):
            cx, cy = rect.center().x(), rect.center().y()
            if up:
                points = [
                    QtCore.QPoint(cx - 4, cy + 2),
                    QtCore.QPoint(cx + 4, cy + 2),
                    QtCore.QPoint(cx, cy - 3)
                ]
            else:
                points = [
                    QtCore.QPoint(cx - 4, cy - 2),
                    QtCore.QPoint(cx + 4, cy - 2),
                    QtCore.QPoint(cx, cy + 3)
                ]
            painter.drawPolygon(QtGui.QPolygon(points))
class ArrowDoubleSpinBox(QtWidgets.QDoubleSpinBox):
    def paintEvent(self, event):
        super().paintEvent(event)
        ArrowSpinBox.draw_spin_arrows(self)
class SlopeSpinBox(ArrowSpinBox):
    """Spin box that steps through the allowed low-pass slopes (dB/Dec)."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setRange(LPF_SLOPES[0], LPF_SLOPES[-1])
        self.setSuffix(" dB/Dec")
        self.setValue(LPF_DEFAULT_SLOPE)
        self.lineEdit().setReadOnly(True)   # change with the arrows / mouse wheel
    def stepBy(self, steps):
        idx = min(range(len(LPF_SLOPES)),
                  key=lambda i: abs(LPF_SLOPES[i] - self.value()))
        idx = max(0, min(len(LPF_SLOPES) - 1, idx + steps))
        self.setValue(LPF_SLOPES[idx])
class FsSpinBox(ArrowSpinBox):
    """Fs spin box: the arrows / mouse wheel step to the next supported Fs, and a
    typed value is rounded to the nearest supported Fs on Enter (or when the box
    loses focus). Values above 8 MHz become 8 MHz, values below 366 Hz become 366 Hz.
    The box is typed and shown in kHz (64 = 64 kHz = 64000 Hz, 0.366 = 366 Hz), but
    value() is always the exact Fs in Hz."""
    def textFromValue(self, hz):
        return f"{hz / 1000.0:.3f}".rstrip("0").rstrip(".")
    def _kHz_text_to_hz(self, text):
        """kHz text -> Hz (None if there is no number)."""
        if self.suffix():
            text = text.replace(self.suffix(), "")
        text = text.replace(self.prefix(), "").strip().replace(",", ".")
        try:
            return int(round(float(text) * 1000.0))
        except ValueError:
            return None
    def valueFromText(self, text):
        hz = self._kHz_text_to_hz(text)
        return self.value() if hz is None else nearest_supported_fs(hz)
    def _typed_hz(self):
        hz = self._kHz_text_to_hz(self.lineEdit().text())
        return self.value() if hz is None else hz
    def commit_text(self):
        hz = nearest_supported_fs(self._typed_hz())
        self.setValue(hz)
        shown = self.prefix() + self.textFromValue(hz) + self.suffix()
        if self.lineEdit().text() != shown:
            self.lineEdit().setText(shown)
    def validate(self, text, pos):
        # Any kHz number may be typed (also above 8000 kHz); it is rounded on Enter.
        t = text.replace(self.suffix(), "").replace(self.prefix(), "").strip()
        if t == "" or t in (".", ","):
            return (QtGui.QValidator.Intermediate, text, pos)
        if re.fullmatch(r"\d{0,6}([.,]\d{0,3})?", t):
            return (QtGui.QValidator.Acceptable, text, pos)
        return (QtGui.QValidator.Invalid, text, pos)
    def keyPressEvent(self, event):
        if event.key() in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter):
            self.commit_text()
            self.selectAll()
            event.accept()
            return
        super().keyPressEvent(event)
    def focusOutEvent(self, event):
        self.commit_text()
        super().focusOutEvent(event)
    def stepBy(self, steps):
        cur = self._typed_hz()
        if steps > 0:
            idx = bisect.bisect_right(SUPPORTED_FS, cur) - 1 + steps
        else:
            idx = bisect.bisect_left(SUPPORTED_FS, cur) + steps
        idx = max(0, min(len(SUPPORTED_FS) - 1, idx))
        self.setValue(SUPPORTED_FS[idx])
        self.selectAll()
class ToggleSwitch(QtWidgets.QCheckBox):
    def __init__(self, text="", parent=None):
        super().__init__(text, parent)
        self.setCursor(QtCore.Qt.PointingHandCursor)
        self.setMinimumHeight(34)
        self.setStyleSheet("""
            QCheckBox {
                background: transparent;
                spacing: 10px;
                color: #E6EDF7;
                font-weight: bold;
                padding: 2px;
            }
        """)
    def sizeHint(self):
        fm = self.fontMetrics()
        text_width = fm.horizontalAdvance(self.text())
        return QtCore.QSize(48 + 12 + text_width + 8, 36)
    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        # Switch dimensions
        track_x = 2
        track_y = (self.height() - 22) // 2
        track_w = 44
        track_h = 22
        knob_d = 16
        if not self.isEnabled():
            track_color = QtGui.QColor("#293542")
            knob_color = QtGui.QColor("#718096")
        elif self.isChecked():
            track_color = QtGui.QColor("#159B70")
            knob_color = QtGui.QColor("#FFFFFF")
        else:
            track_color = QtGui.QColor("#8F3045")
            knob_color = QtGui.QColor("#FFFFFF")
        # Draw switch track
        painter.setPen(QtGui.QPen(
            QtGui.QColor("#35D49A") if (self.isChecked() and self.isEnabled())
            else QtGui.QColor("#60758D" if self.isEnabled() else "#3A4756"), 1
        ))
        painter.setBrush(track_color)
        painter.drawRoundedRect(
            track_x, track_y, track_w, track_h, 11, 11
        )
        # Knob position
        knob_x = (
            track_x + track_w - knob_d - 3
            if self.isChecked()
            else track_x + 3
        )
        knob_y = track_y + (track_h - knob_d) // 2
        # Subtle knob depth / shadow
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor(0, 0, 0, 65))
        painter.drawEllipse(
            knob_x + 1, knob_y + 2, knob_d, knob_d
        )
        # Draw knob
        painter.setBrush(knob_color)
        painter.drawEllipse(
            knob_x, knob_y, knob_d, knob_d
        )
        # Draw label
        text_x = track_x + track_w + 12
        text_y = (self.height() + painter.fontMetrics().ascent()
                  - painter.fontMetrics().descent()) // 2
        if not self.isEnabled():
            painter.setPen(QtGui.QColor("#687789"))
        else:
            painter.setPen(
                QtGui.QColor("#35D49A") if self.isChecked()
                else QtGui.QColor("#FF647C")
            )
        painter.drawText(text_x, text_y, self.text())
        painter.end()
# ---------------------------------------------------------------------------
# Colour themes
# ---------------------------------------------------------------------------
# Histogram divisions are bricks of 100 mV / divisions (5 -> 20 mV); 0 = solid bars.
DIV_OPTIONS = [0, 2, 4, 5, 8, 10]
DEFAULT_DIV = 0
BRICK_GAP_FRAC = 0.16      # black gap between two bricks, as a part of a brick
SOLID_BRICK_V = 0.004      # Inferno with 0 divisions: 4 mV steps without gaps
STEM_THICKNESS_OPTIONS = [1, 2, 3, 4, 5, 6, 8, 10]     # pixels
DEFAULT_STEM_THICKNESS = 2
DEFAULT_SHARPNESS = 0.0
REFLECT_SCALE = 0.5        # floor reflections are 1/2 of the bar height
THEME_MONO, THEME_CYBER, THEME_HEAT = "mono", "cyber", "heat"
THEMES = [
    (THEME_MONO, "Monochromatic Yellow"),
    (THEME_CYBER, "Cyberpunk (Frequencies)"),
    (THEME_HEAT, "Inferno (Amplitudes)"),
]
# bg: plot background, lpf: low-pass colour, reflect: floor reflections on/off
THEME_STYLE = {
    THEME_MONO:  dict(bg="#111821", lpf="#45C5FF", reflect=False),
    THEME_CYBER: dict(bg="#080B14", lpf="#C6FF00", reflect=True),
    THEME_HEAT:  dict(bg="#0C121B", lpf="#C86BFF", reflect=True),
}
# "Frames to display" default per theme, in frames of the spectrum stream (1 in N).
# The 3D themes are heavier to draw, so they refresh less often.
DISPLAY_EVERY_DEFAULT = {THEME_MONO: 10, THEME_CYBER: 20, THEME_HEAT: 20}
DISPLAY_SIM_REDRAWS_PER_S = 30       # Simulation default: about 30 graph redraws per second
DISPLAY_SIM_KEY = "sim"
ROW_GAP = 10                         # gap between the boxes of a row of control boxes
# (position 0..1, (r, g, b))
# Cyberpunk: almost white cyan on the left, ending in a very dark magenta.
CYBER_STOPS = [(0.00, (225, 255, 255)), (0.12, (0, 236, 255)),
               (0.40, (60, 120, 255)), (0.68, (175, 70, 255)),
               (0.88, (255, 35, 205)), (1.00, (105, 0, 85))]
# Heat: light blue -> green -> yellow -> red reached within the first 50 % of
# ADC_MID_COUNT, then a slow change from red to deep red up to ADC_MID_COUNT.
HEAT_STOPS = [(0.00, (140, 216, 255)), (0.16, (45, 205, 95)),
              (0.32, (255, 228, 50)), (0.50, (235, 30, 25)),
              (1.00, (115, 0, 10))]
def stops_color(t, stops):
    """Colour(s) for position(s) t (0..1) on a list of colour stops -> (..., 3)."""
    pos = np.array([s[0] for s in stops], dtype=float)
    cols = np.array([s[1] for s in stops], dtype=float)
    t = np.clip(np.asarray(t, dtype=float), 0.0, 1.0)
    return np.stack([np.interp(t, pos, cols[:, i]) for i in range(3)], axis=-1)
# 128 cyan -> magenta colours; the 65 bins use 65 evenly spaced ones of them.
CYBER_PALETTE = stops_color(np.linspace(0.0, 1.0, 128), CYBER_STOPS)
def cyber_bin_colors():
    idx = np.rint(np.arange(NBINS) * 127.0 / (NBINS - 1)).astype(int)
    return CYBER_PALETTE[idx]
def heat_color(t):
    """Light blue (0) -> green -> yellow -> deep red (1 = ADC_MID_COUNT)."""
    return stops_color(t, HEAT_STOPS)
def shade_rgb(rgb, factor):
    return np.clip(np.asarray(rgb, dtype=float) * factor, 0, 255)
def tint_rgb(rgb, amount):
    rgb = np.asarray(rgb, dtype=float)
    return np.clip(rgb + (255.0 - rgb) * amount, 0, 255)
def block_polys(x, lo, hi, w, dx, dy):
    """Faces of M cuboid blocks seen from the right in oblique view (the depth goes
    up and to the RIGHT by dx, dy). Returns front, top and right-side polygons,
    each of shape (M, 4, 2)."""
    x = np.atleast_1d(np.asarray(x, dtype=float))
    lo = np.atleast_1d(np.asarray(lo, dtype=float))
    hi = np.atleast_1d(np.asarray(hi, dtype=float))
    xl, xr = x - w / 2.0, x + w / 2.0
    def poly(pts):
        return np.stack([np.stack(p, axis=-1) for p in pts], axis=1)
    front = poly([(xl, lo), (xr, lo), (xr, hi), (xl, hi)])
    top = poly([(xl, hi), (xr, hi), (xr + dx, hi + dy), (xl + dx, hi + dy)])
    side = poly([(xr, lo), (xr + dx, lo + dy), (xr + dx, hi + dy), (xr, hi)])
    return front, top, side
def mirror_polys(P, base, k=REFLECT_SCALE):
    """Floor reflection: mirror about y = base, squashed to k times the height."""
    P = np.array(P, dtype=float)
    P[..., 1] = base - k * (P[..., 1] - base)
    return P
def mirror_side_polys(P, base, dy, k=REFLECT_SCALE):
    """Reflection of the right-hand side faces. The floor contact of that face is the
    slanted edge (rising by dy towards the back), so it is mirrored about this edge:
    the reflection starts at the base of the side face and goes straight down."""
    P = np.array(P, dtype=float)
    depth = np.array([0.0, 1.0, 1.0, 0.0])          # vertex order of block_polys' side face
    level = P[..., 1] - depth * dy                  # height above the floor, front view
    P[..., 1] = base + depth * dy - k * (level - base)
    return P
def polys_to_xy(P):
    """(M, 4, 2) closed polygons -> x, y arrays with NaN between them."""
    M = P.shape[0]
    xy = np.empty((M, 6, 2))
    xy[:, :4] = P
    xy[:, 4] = P[:, 0]
    xy[:, 5] = np.nan
    return xy[:, :, 0].ravel(), xy[:, :, 1].ravel()
def qcolor(rgb, alpha=255):
    return QtGui.QColor(int(rgb[0]), int(rgb[1]), int(rgb[2]), int(alpha))
def cyber_gradient(x0, x1, alpha=255, mul=1.0, tint=0.0):
    """Horizontal cyan -> magenta gradient from x0 (0 Hz) to x1 (Fs/2); mul darkens
    and tint lightens it (for the side and top faces of the 3D bars)."""
    g = QtGui.QLinearGradient(x0, 0.0, x1, 0.0)
    for i in range(128):
        g.setColorAt(i / 127.0, qcolor(tint_rgb(shade_rgb(CYBER_PALETTE[i], mul), tint), alpha))
    return g
def heat_gradient(y_of_t, alpha=255, mul=1.0, tint=0.0):
    """Vertical gradient over the amplitude axis. y_of_t(t) is the plot position of
    t * ADC_MID_COUNT; t = 0 (light blue) is the floor, t = 1 deep red."""
    y0, y1 = float(y_of_t(0.0)), float(y_of_t(1.0))
    if abs(y1 - y0) < 1e-12:
        y1 = y0 + 1.0
    g = QtGui.QLinearGradient(0.0, y0, 0.0, y1)
    # dense stops at low amplitude: the colour changes fast there
    for t in np.concatenate([np.linspace(0.0, 0.30, 16), np.linspace(0.34, 1.0, 6)]):
        f = 0.0 if t == 0.0 else (float(y_of_t(t)) - y0) / (y1 - y0)
        g.setColorAt(float(np.clip(f, 0.0, 1.0)),
                     qcolor(tint_rgb(shade_rgb(heat_color(t), mul), tint), alpha))
    return g
def gradient_pen(gradient, width):
    pen = QtGui.QPen(QtGui.QBrush(gradient), float(width))
    pen.setCosmetic(True)
    pen.setCapStyle(QtCore.Qt.RoundCap)
    return pen
def expected_spectrum_rate(fs_hz):
    """Spectrum rate (windows per second) of the Simulation at fs_hz: Fs / 128. Only used
    to pace the simulator; PSoC data is shown by counting the frames that arrive."""
    return float(fs_hz) / N
def ordinal(n):
    """1 -> '1st', 2 -> '2nd', 3 -> '3rd', 4 -> '4th', 11 -> '11th', 21 -> '21st' ..."""
    n = int(n)
    if 10 <= (abs(n) % 100) <= 20:
        suffix = "th"
    else:
        suffix = {1: "st", 2: "nd", 3: "rd"}.get(abs(n) % 10, "th")
    return f"{n}{suffix}"
def app_dir():
    """Folder of this program (of the .exe when frozen): the screenshots go to
    its Captures sub-folder."""
    if getattr(sys, "frozen", False):
        return os.path.dirname(os.path.abspath(sys.executable))
    return os.path.dirname(os.path.abspath(__file__))
class VisibilityGroup:
    """setVisible() for several widgets at once (the PSoC-only control boxes)."""
    def __init__(self, *widgets):
        self.widgets = widgets
    def setVisible(self, on):
        for w in self.widgets:
            w.setVisible(on)
def make_save_icon(size=20, color="#DCE7F4"):
    """A small floppy-disk icon (the "save figure" look), drawn with QPainter."""
    pm = QtGui.QPixmap(size, size)
    pm.fill(QtCore.Qt.transparent)
    p = QtGui.QPainter(pm)
    p.setRenderHint(QtGui.QPainter.Antialiasing)
    pen = QtGui.QPen(QtGui.QColor(color))
    pen.setWidthF(1.6)
    pen.setJoinStyle(QtCore.Qt.RoundJoin)
    p.setPen(pen)
    p.setBrush(QtCore.Qt.NoBrush)
    s = float(size)
    p.drawPolygon(QtGui.QPolygonF([
        QtCore.QPointF(2, 2), QtCore.QPointF(s - 6, 2), QtCore.QPointF(s - 2, 6),
        QtCore.QPointF(s - 2, s - 2), QtCore.QPointF(2, s - 2)]))
    p.drawRect(QtCore.QRectF(6, 2, s - 13, 5))               # shutter
    p.drawRect(QtCore.QRectF(5, s * 0.58, s - 10, s * 0.42 - 3))   # label
    p.end()
    return QtGui.QIcon(pm)
class ElidedLabel(QtWidgets.QLabel):
    """One-line label that shortens its text with ... instead of making the
    window taller or wider; the full text is the tooltip."""
    def __init__(self, text="", parent=None):
        super().__init__("", parent)
        self._full = ""
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        self.setMinimumWidth(10)
        self.setText(text)
    def fullText(self):
        return self._full
    def text(self):
        return self._full
    def setText(self, text):
        self._full = str(text)
        self.setToolTip(self._full)
        self._refresh()
    def _refresh(self):
        width = max(self.width() - 4, 10)
        super().setText(self.fontMetrics().elidedText(
            self._full, QtCore.Qt.ElideRight, width))
    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._refresh()
def depth_offsets(bar_w, pxw, pxh):
    """3D depth in data units, seen from the right (it goes up and to the RIGHT):
    (bar dx, bar dy, surface dx, surface dy). Surfaces (low-pass ribbon, cutoff
    sheets) are about twice as deep as the bars."""
    if not (pxw > 0.0 and pxh > 0.0):
        return 0.0, 0.0, 0.0, 0.0
    d = float(np.clip(0.40 * (bar_w / pxw), 3.0, 12.0))
    s = float(np.clip(2.0 * d, 10.0, 28.0))
    return d * pxw, d * pxh, s * pxw, s * pxh
def warn_once(obj):
    if not getattr(obj, "_warned", False):
        obj._warned = True
        import traceback
        traceback.print_exc()
class BrushSet:
    """Brushes of one group of blocks (gradient brushes allow one group for all bars)."""
    def __init__(self, front, side, top, refl_front, refl_side):
        self.front, self.side, self.top = front, side, top
        self.refl_front, self.refl_side = refl_front, refl_side
class BlockArtItem(pg.GraphicsObject):
    """Bars drawn as 3D cuboids seen from the right (small depth, oblique view).
    `groups` is a list of (colour, x, lo, hi[, top_mask]): blocks that share one
    colour (an (r, g, b) tuple or a BrushSet with gradient brushes); the top face is
    drawn only where top_mask is True (bricks: only the topmost brick of a bar).
    `backing` = (x, hi) is a black column drawn first, so the gaps between bricks are
    black. flat=True draws plain 2D rectangles. With reflect=True the blocks are
    drawn mirrored below the floor, squashed to REFLECT_SCALE of their height,
    slightly skewed and softened (matt glass).
    The drawing paths are built once per data update / zoom and then re-used, so a
    repaint caused by the mouse moving over the plot is cheap."""
    def __init__(self, reflect=False):
        super().__init__()
        self.reflect = reflect
        self.groups = []
        self.backing = None
        self.flat = False
        self.bar_w = 1.0
        self.base = 0.0
        self._rect = QtCore.QRectF(0.0, 0.0, 1.0, 1.0)
        self._cache = None
        self._cache_key = None
        self._warned = False
    def set_blocks(self, groups, bar_w, base, backing=None, flat=False):
        self.prepareGeometryChange()
        self.groups = groups
        self.backing = backing
        self.flat = bool(flat)
        self.bar_w = float(bar_w)
        self.base = float(base)
        self._cache = None
        self._recalc_bounds()
        self.update()
    def _pixel(self):
        try:
            px, py = self.pixelSize()
        except Exception:
            return 0.0, 0.0
        return float(px), float(py)
    def _recalc_bounds(self):
        if not self.groups:
            self._rect = QtCore.QRectF(0.0, 0.0, 1.0, 1.0)
            return
        xs = np.concatenate([g[1] for g in self.groups])
        los = np.concatenate([g[2] for g in self.groups])
        his = np.concatenate([g[3] for g in self.groups])
        pxw, pxh = self._pixel()
        mx = max(30.0 * pxw, self.bar_w)
        my = 16.0 * pxh
        x0 = float(xs.min()) - self.bar_w / 2.0 - mx
        x1 = float(xs.max()) + self.bar_w / 2.0 + mx
        if self.reflect:
            y0 = self.base - REFLECT_SCALE * (float(his.max()) - self.base) - my
            y1 = self.base + my
        else:
            y0 = float(los.min()) - my
            y1 = float(his.max()) + my
        self._rect = QtCore.QRectF(x0, y0, x1 - x0, max(y1 - y0, 1e-9))
    def viewTransformChanged(self):
        self.prepareGeometryChange()
        self._recalc_bounds()
        self.update()
    def viewRangeChanged(self):
        self.viewTransformChanged()
    def boundingRect(self):
        return self._rect
    def dataBounds(self, ax, frac=1.0, orthoRange=None):
        if self.reflect or not self.groups:
            return (None, None)
        if ax == 0:
            xs = np.concatenate([g[1] for g in self.groups])
            return (float(xs.min()), float(xs.max()))
        return (float(min(g[2].min() for g in self.groups)),
                float(max(g[3].max() for g in self.groups)))
    @staticmethod
    def _brushes(spec):
        if isinstance(spec, BrushSet):
            return spec
        rgb = spec
        return BrushSet(QtGui.QBrush(qcolor(rgb, 255)),
                        QtGui.QBrush(qcolor(shade_rgb(rgb, 0.55), 255)),
                        QtGui.QBrush(qcolor(tint_rgb(rgb, 0.30), 255)),
                        QtGui.QBrush(qcolor(rgb, 70)),
                        QtGui.QBrush(qcolor(shade_rgb(rgb, 0.55), 52)))
    def _make_cache(self, pxw, pxh):
        w = self.bar_w
        if self.flat:
            dx = dy = 0.0
        else:
            dx, dy, _sx, _sy = depth_offsets(w, pxw, pxh)
        items = []
        def add(P, brush):
            if P.shape[0] == 0:
                return
            xs, ys = polys_to_xy(P)
            items.append((pg.arrayToQPath(xs, ys, connect="finite"), brush))
        if self.backing is not None and not self.reflect and not self.flat:
            bx, bhi = self.backing
            if len(bx):
                front, _top, side = block_polys(bx, np.full(len(bx), self.base), bhi, w, dx, dy)
                black = QtGui.QBrush(QtGui.QColor(0, 0, 0))
                add(side, black)
                add(front, black)
        for g in self.groups:
            bset = self._brushes(g[0])
            x, lo, hi = g[1:4]
            tmask = g[4] if len(g) > 4 else None
            front, top, side = block_polys(x, lo, hi, w, dx, dy)
            if self.reflect:
                # Matt glass: two slightly shifted copies (soft edges), no lean.
                for P, brush, passes in ((mirror_side_polys(side, self.base, dy), bset.refl_side, (-1.0, 1.0)),
                                         (mirror_polys(front, self.base), bset.refl_front, (-1.2, 1.2))):
                    for off_px in passes:
                        Q = P.copy()
                        Q[..., 0] += off_px * pxw
                        add(Q, brush)
            elif self.flat:
                add(front, bset.front)
            else:
                if tmask is not None:
                    top = top[np.asarray(tmask, dtype=bool)]
                add(side, bset.side)
                add(top, bset.top)
                add(front, bset.front)
        return items
    def paint(self, p, *args):
        if not self.groups:
            return
        try:
            pxw, pxh = self._pixel()
            if not (pxw > 0.0 and pxh > 0.0):
                return
            key = (pxw, pxh)
            if self._cache is None or self._cache_key != key:
                self._cache = self._make_cache(pxw, pxh)
                self._cache_key = key
            p.setRenderHint(QtGui.QPainter.Antialiasing, True)
            p.setPen(QtCore.Qt.NoPen)
            for path, brush in self._cache:
                p.fillPath(path, brush)
        except Exception:
            warn_once(self)
class StemArtItem(pg.GraphicsObject):
    """Thick vertical stems drawn with one (gradient) pen."""
    def __init__(self):
        super().__init__()
        self.x = np.zeros(0)
        self.y0 = np.zeros(0)
        self.y1 = np.zeros(0)
        self.pen = QtGui.QPen(QtCore.Qt.white)
        self._rect = QtCore.QRectF(0.0, 0.0, 1.0, 1.0)
        self._warned = False
    def set_lines(self, x, y0, y1, pen):
        self.prepareGeometryChange()
        self.x = np.asarray(x, dtype=float)
        self.y0 = np.asarray(y0, dtype=float)
        self.y1 = np.asarray(y1, dtype=float)
        self.pen = pen
        self._recalc_bounds()
        self.update()
    def _recalc_bounds(self):
        if self.x.size == 0:
            self._rect = QtCore.QRectF(0.0, 0.0, 1.0, 1.0)
            return
        try:
            pxw, pxh = self.pixelSize()
        except Exception:
            pxw = pxh = 0.0
        step = float(self.x[1] - self.x[0]) if self.x.size > 1 else 1.0
        mx = max(8.0 * float(pxw), step)
        my = 8.0 * float(pxh)
        lo = float(min(self.y0.min(), self.y1.min())) - my
        hi = float(max(self.y0.max(), self.y1.max())) + my
        x0 = float(self.x.min()) - mx
        x1 = float(self.x.max()) + mx
        self._rect = QtCore.QRectF(x0, lo, x1 - x0, max(hi - lo, 1e-9))
    def viewTransformChanged(self):
        self.prepareGeometryChange()
        self._recalc_bounds()
        self.update()
    def viewRangeChanged(self):
        self.viewTransformChanged()
    def boundingRect(self):
        return self._rect
    def dataBounds(self, ax, frac=1.0, orthoRange=None):
        if self.x.size == 0:
            return (None, None)
        if ax == 0:
            return (float(self.x.min()), float(self.x.max()))
        return (float(min(self.y0.min(), self.y1.min())),
                float(max(self.y0.max(), self.y1.max())))
    def paint(self, p, *args):
        if self.x.size == 0:
            return
        try:
            p.setRenderHint(QtGui.QPainter.Antialiasing, True)
            n = self.x.size
            xs = np.empty(n * 3)
            ys = np.empty(n * 3)
            xs[0::3] = self.x
            xs[1::3] = self.x
            xs[2::3] = np.nan
            ys[0::3] = self.y0
            ys[1::3] = self.y1
            ys[2::3] = np.nan
            p.setPen(self.pen)
            p.drawPath(pg.arrayToQPath(xs, ys, connect="finite"))
        except Exception:
            if not self._warned:
                self._warned = True
                import traceback
                traceback.print_exc()
def sync_view_rect(item):
    """Give a full-view item a bounding rect that matches the current view range
    (a huge rect makes Qt compute broken update regions and leaves stale pixels)."""
    vb = item.getViewBox()
    if vb is None:
        return
    (x0, x1), (y0, y1) = vb.viewRange()
    mx, my = (x1 - x0) * 0.05, (y1 - y0) * 0.05
    new = QtCore.QRectF(x0 - mx, y0 - my, (x1 - x0) + 2 * mx, (y1 - y0) + 2 * my)
    if new != item._rect:
        item.prepareGeometryChange()
        item._rect = new
class GlassFloorItem(pg.GraphicsObject):
    """Matt glass floor below zero amplitude: a translucent panel with a (very
    slight) top-to-bottom gradient that frosts the reflections more and more with
    depth. It always spans the whole view (left, right and bottom), so it keeps
    going when zoomed out. Its top edge sits where the 3D bars end on the floor."""
    def __init__(self):
        super().__init__()
        self.base = 0.0
        self.bar_w = 1.0
        self.use_depth = False
        self.color = QtGui.QColor("#111821")
        self.active = False
        self._rect = QtCore.QRectF(0.0, 0.0, 1.0, 1.0)
        self._warned = False
    def set_state(self, base, bar_w, use_depth, color_hex, active):
        self.base = float(base)
        self.bar_w = float(bar_w)
        self.use_depth = bool(use_depth)
        self.color = QtGui.QColor(color_hex)
        self.active = bool(active)
        sync_view_rect(self)
        self.update()
    def viewRangeChanged(self):
        sync_view_rect(self)
        self.update()
    def viewTransformChanged(self):
        sync_view_rect(self)
        self.update()
    def floor_top(self):
        try:
            pxw, pxh = self.pixelSize()
        except Exception:
            return self.base
        if not self.use_depth:
            return self.base
        return self.base + depth_offsets(self.bar_w, float(pxw), float(pxh))[1]
    def boundingRect(self):
        return self._rect
    def dataBounds(self, ax, frac=1.0, orthoRange=None):
        return (None, None)
    def paint(self, p, *args):
        if not self.active:
            return
        try:
            vb = self.getViewBox()
            if vb is None:
                return
            (x0, x1), (y0, y1) = vb.viewRange()
            top = self.floor_top()
            if y0 >= top:
                return
            c = self.color
            r, g, b = c.red(), c.green(), c.blue()
            lite = QtGui.QColor(min(255, r + 26), min(255, g + 30), min(255, b + 38))
            dark = QtGui.QColor(int(r * 0.55), int(g * 0.55), int(b * 0.6))
            grad = QtGui.QLinearGradient(0.0, top, 0.0, y0)     # always top -> bottom
            lite.setAlpha(40)
            grad.setColorAt(0.0, lite)
            c.setAlpha(105)
            grad.setColorAt(0.35, c)
            dark.setAlpha(215)
            grad.setColorAt(1.0, dark)
            p.fillRect(QtCore.QRectF(x0, y0, x1 - x0, top - y0), QtGui.QBrush(grad))
            # thin highlight where the floor begins
            pen = QtGui.QPen(QtGui.QColor(255, 255, 255, 60), 1.0)
            pen.setCosmetic(True)
            p.setPen(pen)
            p.drawLine(QtCore.QPointF(x0, top), QtCore.QPointF(x1, top))
        except Exception:
            warn_once(self)
class GridItem(pg.GraphicsObject):
    """Grid for the glass-floor themes: the lines stop at the floor, so there are
    no graph lines in the floor region (pyqtgraph's own grid would cross it)."""
    def __init__(self, plot_widget):
        super().__init__()
        self.pw = plot_widget
        self.base = 0.0
        self.bar_w = 1.0
        self.use_depth = False
        self.active = False
        self._tick_cache = {}
        self._rect = QtCore.QRectF(0.0, 0.0, 1.0, 1.0)
        self._warned = False
    def set_state(self, active, base, bar_w, use_depth):
        self.active = bool(active)
        self.base = float(base)
        self.bar_w = float(bar_w)
        self.use_depth = bool(use_depth)
        sync_view_rect(self)
        self.update()
    def viewRangeChanged(self):
        sync_view_rect(self)
        self.update()
    def viewTransformChanged(self):
        sync_view_rect(self)
        self.update()
    def boundingRect(self):
        return self._rect
    def dataBounds(self, ax, frac=1.0, orthoRange=None):
        return (None, None)
    def _ticks(self, axis, lo, hi):
        try:
            ax = self.pw.getAxis(axis)
            size = ax.width() if axis in ("bottom", "top") else ax.height()
            key = (axis, round(lo, 9), round(hi, 9), round(float(size), 1))
            hit = self._tick_cache.get(key)
            if hit is None:
                hit = [list(vals) for _spacing, vals in ax.tickValues(lo, hi, size)][:2]
                if len(self._tick_cache) > 24:
                    self._tick_cache.clear()
                self._tick_cache[key] = hit
            return hit
        except Exception:
            return [list(np.linspace(lo, hi, 9))]
    def paint(self, p, *args):
        if not self.active:
            return
        try:
            vb = self.getViewBox()
            if vb is None:
                return
            (x0, x1), (y0, y1) = vb.viewRange()
            top = self.base
            if self.use_depth:
                pxw, pxh = self.pixelSize()
                top += depth_offsets(self.bar_w, float(pxw), float(pxh))[1]
            ystart = max(y0, top)
            for level, (xs, ys) in enumerate(zip(self._ticks("bottom", x0, x1),
                                                 self._ticks("left", y0, y1))):
                pen = QtGui.QPen(QtGui.QColor(200, 214, 232, 52 if level == 0 else 22), 1.0)
                pen.setCosmetic(True)
                p.setPen(pen)
                for x in xs:
                    p.drawLine(QtCore.QPointF(x, ystart), QtCore.QPointF(x, y1))
                for y in ys:
                    if y >= top:
                        p.drawLine(QtCore.QPointF(x0, y), QtCore.QPointF(x1, y))
        except Exception:
            warn_once(self)
class ValueListSpinBox(ArrowSpinBox):
    """Up / down arrows step through a fixed list of allowed values (no typing)."""
    def __init__(self, values, default, suffix="", zero_text=None, parent=None):
        super().__init__(parent)
        self._values = list(values)
        self._suffix = suffix
        self._zero_text = zero_text
        self.setRange(0, len(self._values) - 1)
        self.setValue(self._values.index(default))
        self.lineEdit().setReadOnly(True)
        self.setKeyboardTracking(False)
    def textFromValue(self, index):
        v = self._values[max(0, min(int(index), len(self._values) - 1))]
        if v == 0 and self._zero_text:
            return self._zero_text
        return f"{v}{self._suffix}"
    def current(self):
        return self._values[self.value()]
class DisplayEverySpinBox(ValueListSpinBox):
    """"Frames to display": every, 1 in 2, ... 1 in 50 (fixed list, no typing)."""
    def __init__(self, parent=None):
        super().__init__(DISPLAY_EVERY_OPTIONS, DISPLAY_EVERY_DEFAULT[THEME_MONO], parent=parent)
    def textFromValue(self, index):
        n = self._values[max(0, min(int(index), len(self._values) - 1))]
        return "every" if n == 1 else f"1 in {n}"
    def set_nearest(self, wanted):
        """Select the listed value that is closest to `wanted`."""
        self.setValue(min(range(len(self._values)),
                          key=lambda i: abs(self._values[i] - wanted)))

# ---------------------------------------------------------------------------
# Accuracy measurement model: what the analyzer will show for a known input signal
# ---------------------------------------------------------------------------
ACC_SIGNALS = ["DC", "Sin", "Tri", "Sqr"]
ACC_HARMONIC_ORDERS = (1, 3, 5)   # symmetric Tri / Sqr waves only have odd harmonics
ACC_PHASES = 16                      # signal phases averaged (the PSoC does not know the phase)
def acc_expected(signal, amplitude, order):
    """Ideal amplitude (volts peak) of the order-th harmonic (1 = fundamental) of the
    signal. amplitude = DC level, or the 0-to-peak value of a Sin / Tri / Sqr wave:
    a square wave's fundamental is 4/pi (+27 %) higher, a triangle's 8/pi^2 (-19 %) lower."""
    a = abs(float(amplitude))
    if signal == "Sqr":
        return 4.0 * a / (np.pi * order)
    if signal == "Tri":
        return 8.0 * a / (np.pi ** 2 * order ** 2)
    return a
def acc_wave(signal, theta):
    """Unit-amplitude waveform: sine, triangle or square."""
    s = np.sin(theta)
    if signal == "Sqr":
        return np.where(s >= 0.0, 1.0, -1.0)
    if signal == "Tri":
        return (2.0 / np.pi) * np.arcsin(s)
    return s
def acc_fold(f, fs):
    """Frequency (0 .. fs/2) at which a component of frequency f shows up after sampling."""
    r = float(f) % float(fs)
    return float(fs) - r if r > fs / 2.0 else r
def acc_bins(codes, w, dc_mode, mid_sub):
    """The firmware's FFT of one block of ADC codes, bin magnitudes in ADC counts:
    DC mode 1 transforms the raw codes, 2 subtracts the mid code, 3 and 4 also remove
    the window-weighted block mean (3 puts the absolute DC level back into bin 0)."""
    s = np.asarray(codes, dtype=float)
    if dc_mode != DC_MODE_RAW:
        s = s - mid_sub
    mean = 0.0
    if dc_mode in (DC_MODE_MEAN, DC_MODE_MEAN_AC):
        mean = float(np.sum(w * s) / np.sum(w))
        s = s - mean
    mag = np.abs(np.fft.rfft(w * s)) / float(np.sum(w))
    mag[1:-1] *= 2.0                       # one-sided spectrum: bin 0 and Nyquist keep 1x
    if dc_mode == DC_MODE_MEAN:
        mag[0] = abs(mean + mid_sub)
    return mag
_ACC_SHAPE = {}
def acc_window_shape(win_id):
    """Response of the window around a bin. For a tone at a distance d (0 .. 0.5 bin) from
    its strongest bin: gp(d) = gain of that bin, gn(d) = gain of its neighbour on the
    tone's side (1 - d bins away), r(d) = gn / gp. Gains are 1.0 at the bin centre."""
    if win_id not in _ACC_SHAPE:
        w = window_coeffs(win_id)
        n = np.arange(N)
        def gain(delta):
            ph = np.exp(-2j * np.pi * np.outer(np.atleast_1d(delta), n) / N)
            return np.abs(np.sum(w * ph, axis=1)) / float(np.sum(w))
        d = np.linspace(0.0, 0.5, 201)
        gp, gn = gain(d), gain(1.0 - d)
        r = np.maximum.accumulate(gn / np.maximum(gp, 1e-12))
        r = r + np.linspace(0.0, 1e-9, r.size)          # strictly increasing for np.interp
        _ACC_SHAPE[win_id] = (d, gp, gn, r)
    return _ACC_SHAPE[win_id]
def acc_interpolate(volts, b, win_id):
    """Corrected amplitude of a tone that lies between two bins, from the bin values only
    (volts = the 65 displayed bin amplitudes, b = the tone's position in bins):
      1. the strongest bin and its stronger neighbour give the ratio r = m_neighbour / m_peak;
      2. the window's known shape turns that ratio into the tone's distance d from the peak bin;
      3. the amplitude is the least-squares fit A = (m_p g_p + m_n g_n) / (g_p^2 + g_n^2),
         with g_p, g_n the window gains at that distance.
    Returns (amplitude, interpolated). Close to DC or Nyquist the mirror image of the tone
    disturbs the bins, so the strongest bin is returned as it is (interpolated = False)."""
    k0 = min(max(int(np.floor(b + 1e-9)), 0), NBINS - 1)
    k1 = min(max(int(np.ceil(b - 1e-9)), 0), NBINS - 1)
    kp = k0 if volts[k0] >= volts[k1] else k1
    if kp < 2 or kp > NBINS - 3:
        return float(volts[kp]), False
    kn = kp + 1 if volts[kp + 1] >= volts[kp - 1] else kp - 1
    mp, mn = float(volts[kp]), float(volts[kn])
    if mp <= 0.0:
        return 0.0, True
    d_grid, gp, gn, r = acc_window_shape(win_id)
    d = float(np.interp(min(mn / mp, float(r[-1])), r, d_grid))
    g_p, g_n = float(np.interp(d, d_grid, gp)), float(np.interp(d, d_grid, gn))
    return (mp * g_p + mn * g_n) / (g_p * g_p + g_n * g_n), True
def acc_estimate(cfg, fs, signal, freq, amp, offset, order, win_id, dc_mode,
                 lpf=None, boost=False):
    """Expected amplitude of the chosen harmonic and the amplitude the analyzer will show
    for it (volts peak), through the whole chain: sampling at fs (aliasing included), ADC
    range / clipping / quantization, the low pass (lpf = (cutoff_hz, slope) or None),
    the window (also the scalloping loss between two bins), the DC mode and the
    amplitude correction (boost). The two bins around the harmonic are then combined with
    the window's known shape (acc_interpolate) into a corrected amplitude: that is the
    estimate the error is measured with. 'peak' is the plain reading of the strongest bin.
    Everything is averaged over ACC_PHASES signal phases."""
    vpc = cfg.volts_per_code
    code_span = cfg.code_max - cfg.code_min
    if vpc is None or code_span <= 0 or fs <= 0:
        return None
    v_min = cfg.v_min_uv / 1e6
    v_span = (cfg.v_max_uv - cfg.v_min_uv) / 1e6
    mid_sub = 0 if cfg.coding == 2 else (cfg.code_max + 1) // 2
    w = window_coeffs(win_id)
    t = np.arange(N) / float(fs)
    if signal == "DC":
        f_h = f_a = 0.0
        phases = [0.0]
    else:
        f_h = order * float(freq)
        f_a = acc_fold(f_h, fs)
        phases = [(i + 0.37) * 2.0 * np.pi / ACC_PHASES for i in range(ACC_PHASES)]
    b = f_a * N / float(fs)
    k0 = min(max(int(np.floor(b + 1e-9)), 0), NBINS - 1)
    k1 = min(max(int(np.ceil(b - 1e-9)), 0), NBINS - 1)
    bin_gain = np.ones(NBINS)
    if lpf is not None:
        bin_gain = np.asarray(lpf_gain(np.arange(NBINS) * fs / N, fs, lpf[0], lpf[1]), dtype=float)
        bin_gain[0] = 1.0                  # DC passes the filter unchanged
    estimates = []
    peaks = []
    volts_sum = np.zeros(NBINS)
    interpolated = False
    clipped = False
    for phase in phases:
        if signal == "DC":
            v = np.full(N, float(amp))
        else:
            v = offset + amp * acc_wave(signal, 2.0 * np.pi * freq * t + phase)
        codes = np.rint((v - v_min) / v_span * code_span) + cfg.code_min
        if codes.min() <= cfg.code_min or codes.max() >= cfg.code_max:
            clipped = True
        codes = np.clip(codes, cfg.code_min, cfg.code_max)
        mags = acc_bins(codes, w, dc_mode, mid_sub) * bin_gain
        if boost:
            mags = boost_peaks(mags)
        volts = mags * vpc
        volts_sum += volts
        peaks.append(max(volts[k0], volts[k1]))
        if signal == "DC":
            estimates.append(float(volts[0]))
        else:
            value, interpolated = acc_interpolate(volts, b, win_id)
            estimates.append(value)
    expected = acc_expected(signal, amp, order)
    estimated = float(np.mean(estimates))
    error = (estimated - expected) / expected * 100.0 if expected > 0.0 else None
    return dict(expected=expected, estimated=estimated, error=error, peak=float(np.mean(peaks)),
                interpolated=interpolated, f_h=f_h, f_a=f_a,
                bin=b, k0=k0, k1=k1, aliased=(signal != "DC" and f_h > fs / 2.0 + 1e-9),
                clipped=clipped, volts=volts_sum / float(len(phases)))

ACC_WHAT = ["Frequency", "Amplitude"]
ACC_AMP_MODES = ["Raw bin", "Interpolated"]
_ACC_GAIN = {}
def acc_gain_table(win_id):
    """Window gain around a bin, |W(delta)| / sum(w), for delta = -4 .. +4 bins."""
    if win_id not in _ACC_GAIN:
        w = window_coeffs(win_id)
        n = np.arange(N)
        dl = np.linspace(-4.0, 4.0, 3201)
        g = np.abs(np.exp(-2j * np.pi * np.outer(dl, n) / N) @ w) / float(np.sum(w))
        _ACC_GAIN[win_id] = (dl, g)
    return _ACC_GAIN[win_id]
def acc_mainlobe(win_id):
    """Half width (bins) of the window's main lobe: first point where the gain
    falls below 1 % of the peak."""
    dl, g = acc_gain_table(win_id)
    pos = dl >= 0.0
    d, gg = dl[pos], g[pos]
    below = np.nonzero(gg < 0.01 * gg[0])[0]
    return float(d[below[0]]) if below.size else 4.0
def acc_edge_note(pos, win_id):
    """Warning when a tone is within the main lobe of DC or Nyquist: there its mirror
    image (and the DC) overlap with it, and no window fit can separate them."""
    lobe = acc_mainlobe(win_id)
    if pos < lobe:
        return f"within {lobe:.1f} bins of DC: main lobe of this window overlaps its mirror image"
    if pos > (NBINS - 1) - lobe:
        return f"within {lobe:.1f} bins of Nyquist: main lobe overlaps its mirror image"
    return None
def acc_dc_leak(win_id):
    """Reading of bin k per volt of DC (bin 0 reads 1.0 per volt)."""
    w = window_coeffs(win_id)
    leak = 2.0 * np.abs(np.fft.rfft(w)) / float(np.sum(w))
    leak[0] = 1.0
    return leak
def acc_fit_tone(volts, kp, win_id, dc_mode):
    """Position and amplitude of the tone whose strongest bin is kp, from the RECEIVED
    bins kp-1, kp, kp+1: least-squares fit of the window's known response,
        bin_k = A * |W(k - kp - d)|,  d = -0.5 .. +0.5 bin.
    Bin 0 is never used. In DC modes 1 / 2 the DC is still in the signal and leaks into
    the low bins (how much depends on the window): a bin where that leakage is more
    than 5 % of the peak is left out of the fit.
    Returns dict(pos, amp, bins, ok, dc_hit)."""
    volts = np.asarray(volts, dtype=float)
    mp = float(volts[kp])
    dc_hit = False
    usable = []
    leak = acc_dc_leak(win_id)
    v0 = float(volts[0]) if dc_mode in (DC_MODE_RAW, DC_MODE_MIDPOINT) else 0.0
    for k in (kp - 1, kp, kp + 1):
        if k < 1 or k > NBINS - 1:
            continue
        if v0 > 0.0 and leak[k] * v0 > 0.05 * mp:
            if k == kp:
                dc_hit = True
            continue
        usable.append(k)
    if mp <= 0.0 or kp not in usable or len(usable) < 2:
        return dict(pos=float(kp), amp=mp, bins=usable, ok=False, dc_hit=dc_hit or v0 > 0.0)
    dl, g = acc_gain_table(win_id)
    ks = np.array(usable, dtype=float)
    m = volts[usable]
    d = np.linspace(-0.5, 0.5, 401)
    pos = kp + d[:, None]
    def gain(x):
        return np.interp(x.ravel(), dl, g, left=0.0, right=0.0).reshape(x.shape)
    # The tone and its mirror images (at -pos and at N - pos, i.e. the other side of
    # DC / Nyquist) overlap near the spectrum edges; with an unknown phase their bin
    # contributions add in power.
    G = np.sqrt(gain(ks[None, :] - pos) ** 2 + gain(ks[None, :] + pos) ** 2
                + gain(ks[None, :] - (N - pos)) ** 2)
    A = (G @ m) / np.maximum(np.sum(G * G, axis=1), 1e-18)
    resid = np.sum((m[None, :] - A[:, None] * G) ** 2, axis=1)
    i = int(np.argmin(resid))
    return dict(pos=kp + float(d[i]), amp=float(A[i]), bins=usable, ok=True, dc_hit=False)
def acc_measure_frequency(volts, kp, fs, win_id, dc_mode):
    """Frequency of the tone whose strongest bin is kp (see acc_fit_tone)."""
    fit = acc_fit_tone(volts, kp, win_id, dc_mode)
    return fit["pos"] * fs / N, fit
def acc_raw_bin(volts, b, signal, win_id, dc_mode):
    """Strongest received bin at the expected position of the component (floor / ceil
    of b, widened by one bin each side for the clock error). DC lives in bin 0; an AC
    component never picks bin 0, and in DC modes 1 / 2 the bins are compared by how
    far they rise above the DC leakage of the window, so leakage is never mistaken
    for the tone."""
    if signal == "DC":
        return 0
    lo = max(1, int(np.floor(b + 1e-9)) - 1)
    hi = min(NBINS - 1, int(np.ceil(b - 1e-9)) + 1)
    if hi < lo:
        lo = hi = min(max(int(round(b)), 1), NBINS - 1)
    score = np.asarray(volts[lo:hi + 1], dtype=float).copy()
    if dc_mode in (DC_MODE_RAW, DC_MODE_MIDPOINT):
        score -= acc_dc_leak(win_id)[lo:hi + 1] * float(volts[0])
    return lo + int(np.argmax(score))

class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        # Only two window modes: maximised (title bar with minimise + close; the
        # maximise button is greyed out because it has no hint) and fullscreen.
        self.setWindowFlags(QtCore.Qt.Window | QtCore.Qt.CustomizeWindowHint
                            | QtCore.Qt.WindowTitleHint
                            | QtCore.Qt.WindowMinimizeButtonHint
                            | QtCore.Qt.WindowCloseButtonHint)
        self.window_mode_full = False
        self.applied_amp_pct = AMP_CORR_DEFAULT_PCT
        self._frames_msg_until = 0.0              # capture message shown until this time
        self._fit_timer = QtCore.QTimer(self)     # one fit, after a mode change has settled
        self._fit_timer.setSingleShot(True)
        self._fit_timer.timeout.connect(self.fit_work_area)
        self._frames_msg_timer = QtCore.QTimer(self)
        self._frames_msg_timer.setSingleShot(True)
        self._frames_msg_timer.timeout.connect(self.end_frames_message)
        self.setWindowTitle("PSoC-5LP Spectrum Analyzer | 128-point FFT")
        self.resize(1150, 768)
        self.reader = None
        self.theme_key = THEME_MONO
        self.connect_started = None      # when Connect was pressed
        self._last_plot_time = 0.0       # for the redraw rate limit
        self._plot_acc = 0.0             # frames counted towards the next graph redraw
        # "Frames to display" per theme, in frames of the spectrum stream (before the
        # TX decimation); the spin box shows target / TX decimation (see sync_display_option).
        self.display_target = dict(DISPLAY_EVERY_DEFAULT)
        self.display_target[DISPLAY_SIM_KEY] = None     # None = default (about 30 redraws/s)
        self._display_sync = False       # True while the spin box is set by the program
        self._lpf_marker_dx = 0.0        # -3 dB dot offset on the 3D low-pass surface
        self._lpf_surface = False
        self._in_lpf_refresh = False
        self.SPECTRUM_COLOR = "#FFE04A"   # chrome yellow (Monochromatic Yellow theme)
        self.frame_no = 0
        self.last_time = None
        self.rate = 0.0
        # PC receive rate: frames that reach the PC per second (1-second windows).
        self._rx_count = 0
        self._rx_t0 = None
        self.pc_rate = None              # last PC receive rate (frames/s), for the PC score
        self.fs = 8000
        # DC mode currently active on the PSoC (DC_MODE_*).
        self.dc_mode = DEFAULT_DC_MODE
        # Spectrum update rate last reported by the PSoC (None = unknown).
        self.psoc_rate = None
        # TX decimation currently applied on the PSoC (every Nth spectrum is sent).
        self.applied_dec = DEFAULT_TX_DEC
        # Fs (Hz) last sent to the PSoC / to be sent on Connect.
        self.applied_fs_hz = DEFAULT_FS_HZ
        # ADC resolution / range last sent to the PSoC / to be sent on Connect, and
        # what the next configuration packet must report (None = nothing pending).
        self.applied_adc_bits = DEFAULT_ADC_BITS
        self._adc_verify = None
        # Fs the next spectrum frame must report (to confirm the PSoC took it).
        self._fs_verify = None
        self._fs_verify_frames = 0
        self._fs_wait_config = False     # frames before the PSoC's restart message are old
        self._fs_deadline = 0.0
        self._rate_bad_count = 0         # consecutive statistics with a wrong sample rate
        self._last_plot_fs = None
        self._last_scale_index = None
        self.mags = np.zeros(NBINS)
        # Average of the last PEAK_AVERAGE_FRAMES frames, used by "Top peaks".
        self.peak_mags = np.zeros(NBINS)
        self.peak_accum = np.zeros(NBINS)
        self.peak_count = 0
        self.current_freq = np.arange(NBINS) * (self.fs / N)
        self.current_plot_y = np.zeros(NBINS)
        self.current_baseline = 0.0
        # Start in Simulation mode with a defined virtual ADC configuration.
        # This must exist before the first call to update_plot().
        self.adc_config = ADCConfig(
            resolution_bits=12,
            coding=0,
            v_min_uv=0,
            v_max_uv=2_048_000,
            code_min=0,
            code_max=4095
        )
        self.serial_config_received = True
        self.last_serial_frame_time = None
        self.connection_state = "simulation"
        # Window actually in use (sent to the PSoC / used by the simulator).
        # The combo box only holds the *pending* selection until Apply Window.
        self.applied_window_id = DEFAULT_WINDOW_ID
        # Cutoff (Hz) currently applied to the PSoC low pass; 0 = disabled.
        self.applied_lpf_hz = 0
        # True while the serial port is open (set by update_connection_indicator).
        self.serial_open = False
        self._overlay_key = None
        # Highest point of the low-pass line in the current scale (None = hidden).
        self.lpf_curve_top = None
        self._fit_lpf_y = False
        # Low pass: applied settings are kept separate from editable settings.
        self.applied_lpf_slope = LPF_DEFAULT_SLOPE
        self._lpf_available = None
        self._lpf_pending = False
        self._lpf_dirty = False
        self.lpf_dragging = False
        self.port_descriptions = {}
        self.lpf_marker_xy = None
        self.build_ui()
        self.refresh_ports()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.periodic_update)
        self.sync_display_option()
        self.timer.start(self.sim_timer_ms())
    def eventFilter(self, obj, event):
        if hasattr(self, "plot_overlay") and obj is self.plot.viewport():
            et = event.type()
            if et == QtCore.QEvent.Resize:
                # Keep the "not connected" veil exactly the size of the plot.
                self.plot_overlay.setGeometry(self.plot.viewport().rect())
            elif et in (QtCore.QEvent.MouseButtonPress,
                        QtCore.QEvent.MouseMove,
                        QtCore.QEvent.MouseButtonRelease):
                if self.handle_lpf_drag(event, et):
                    return True
        return super().eventFilter(obj, event)
    def lpf_marker_hit(self, pos, radius=14):
        """True if the viewport pixel `pos` is on the -3 dB dot."""
        if self.lpf_marker_xy is None or not self.lpf_marker.isVisible():
            return False
        vb = self.plot.plotItem.vb
        p = self.plot.mapFromScene(
            vb.mapViewToScene(QtCore.QPointF(*self.lpf_marker_xy)))
        d = pos - p
        return d.x() * d.x() + d.y() * d.y() <= radius * radius
    def handle_lpf_drag(self, event, et):
        """Grab the -3 dB dot with the left mouse button and drag it sideways
        to change the cutoff frequency. Returns True if the event was used."""
        QE = QtCore.QEvent
        viewport = self.plot.viewport()
        if et == QE.MouseButtonPress:
            if (event.button() == QtCore.Qt.LeftButton
                    and self.lpf_marker_hit(event.pos())):
                self.lpf_dragging = True
                viewport.setCursor(QtCore.Qt.ClosedHandCursor)
                return True
            return False
        if et == QE.MouseMove:
            if self.lpf_dragging:
                vb = self.plot.plotItem.vb
                x = vb.mapSceneToView(self.plot.mapToScene(event.pos())).x()
                self.set_cutoff_from_drag(x)
                return True
            if self.lpf_marker_hit(event.pos()):
                viewport.setCursor(QtCore.Qt.SizeHorCursor)
            else:
                viewport.unsetCursor()
            return False
        if et == QE.MouseButtonRelease and self.lpf_dragging:
            self.lpf_dragging = False
            viewport.unsetCursor()
            return True
        return False
    def set_cutoff_from_drag(self, x_hz):
        nyq = self.fs / 2.0
        max_hz = max(LPF_MIN_HZ, int(nyq) - 1)
        x_hz = x_hz - self._lpf_marker_dx      # dot sits mid-way on the 3D surface
        hz = int(round(max(LPF_MIN_HZ, min(x_hz, max_hz))))
        if hz != self.cutoff.value():
            self.cutoff.setValue(hz)      # updates the pending preview only
    def refresh_connection_label(self):
        if self.mode.currentText() == "Simulation":
            text, colour = "Not connected", "#5B6B7E"      # greyed out
        elif self.serial_open:
            text, colour = "Connected", "#35D49A"
        else:
            text, colour = "Not connected", "#FF647C"
        self.connection_label.setText(text)
        self.connection_label.setStyleSheet(f"color: {colour}; font-weight: bold;")
    def update_plot_overlay(self):
        """Grey veil + bold message over the plot while no PSoC data is shown.
        Hidden in Simulation mode and while spectra are streaming."""
        if self.mode.currentText() == "Simulation":
            key = None
        elif self.reader is None:
            key = ("Not connected to PSoC", "Select a COM port and press Connect")
        elif self.last_serial_frame_time is None:
            waited = (time.perf_counter() - self.connect_started) if self.connect_started else 0.0
            if waited > 4.0:
                key = ("No response from PSoC", "Check baudrate and try again")
            elif not self.serial_open:
                key = ("Connecting to PSoC...", "")
            else:
                key = ("Connected - waiting for data...", "")
        elif time.perf_counter() - self.last_serial_frame_time > 1.5:
            key = ("No data from PSoC", "Check baudrate and try again")
        else:
            key = None
        # The low pass is only available while spectra are streaming.
        streaming = (key is None and self.mode.currentText() != "Simulation")
        if streaming != self._lpf_available:
            self.set_lpf_available(streaming)
        if key == self._overlay_key:
            return
        self._overlay_key = key
        ov = self.plot_overlay
        if key is None:
            ov.hide()
            return
        html = f"<p style='font-size:24pt'><b>{key[0]}</b></p>"
        if key[1]:
            html += f"<p style='font-size:11pt'>{key[1]}</p>"
        ov.setText(html)
        ov.setGeometry(self.plot.viewport().rect())
        ov.show()
        ov.raise_()
    def update_cut_lines(self):
        """Dotted cutoff lines (glass-floor themes): from the floor to the view top."""
        if self._cut_state is None:
            return
        base, cur, applied = self._cut_state
        top = float(self.plot.plotItem.vb.viewRange()[1][1])
        self.lpf_cut_cur.setData([cur, cur], [base, top])
        if applied is not None:
            self.lpf_cut_app.setData([applied, applied], [base, top])
    def on_view_changed_lpf(self, *_):
        """The view top moved: the cutoff lines follow it."""
        if self._cut_state is not None and self.lpf_cut_cur.isVisible() and not self._in_lpf_refresh:
            self._in_lpf_refresh = True
            try:
                self.update_cut_lines()
            finally:
                self._in_lpf_refresh = False
    def refresh_lpf_overlay(self):
        self.update_lpf_curve(self.scale.currentIndex())
    def update_lpf_curve(self, scale_index):
        """Show the filter response and distinguish applied vs pending Fc.

        White dotted vertical line: cutoff currently applied to the PSoC.
        Blue dotted vertical line: editable cutoff preview.
        """
        cfg = self.adc_config
        vpc = cfg.volts_per_code if cfg else None
        show = (self.lpf_on.isChecked() and self.cutoff.value() > 0
                and self.mode.currentText() == "Serial (PSoC)"
                and self.reader is not None and vpc is not None
                and self.fs > 0)
        items = (self.lpf_fill, self.lpf_curve, self.lpf_original_vline,
                 self.lpf_vline, self.lpf_marker, self.lpf_label)
        if not show:
            self.lpf_curve_top = None
            self.lpf_marker_xy = None
            if self.lpf_dragging:
                self.lpf_dragging = False
                self.plot.viewport().unsetCursor()
            for item in items + (self.lpf_cut_cur, self.lpf_cut_app):
                if item.isVisible():
                    item.setVisible(False)
            self._lpf_surface = False
            return

        fs = float(self.fs)
        nyq = fs / 2.0
        fc = float(self.cutoff.value())
        slope = int(self.slope.value())

        # Gain 1 (0 dB) sits at ADC_MID_COUNT (half of the ADC code span).
        mid_counts = self.adc_mid_counts()
        ref_v = mid_counts * vpc
        if scale_index == 0:
            conv = lambda g: ref_v * g
        elif scale_index == 1:
            conv = lambda g: ref_v / np.sqrt(2.0) * g
        elif scale_index == 2:
            conv = lambda g: mid_counts * g
        else:
            full_scale_peak_v = max((cfg.v_max_uv - cfg.v_min_uv) / 1e6 / 2.0, 1e-12)
            conv = lambda g: 20.0 * np.log10(
                np.maximum(ref_v * g / full_scale_peak_v, 1e-6))

        x_start = 0.0
        if self.plot_style.currentData() == "Histogram":
            # start at the left edge of the bin-0 bar instead of the middle of it
            x_start = -0.5 * (fs / N) * (0.7 if self.theme_key == THEME_MONO else 0.62)
        f = np.linspace(x_start, nyq, 500)
        y = conv(lpf_gain(np.maximum(f, 0.0), fs, fc, slope))     # flat left of 0 Hz
        y_mark = float(conv(float(lpf_gain(fc, fs, fc, slope))))
        baseline = -120.0 if scale_index == 3 else 0.0
        self.lpf_fill.setFillLevel(baseline)
        self.lpf_fill.setData(f, y)
        self.lpf_curve.setData(f, y)

        # Blue follows the editable value. White remains at the applied value.
        self.lpf_vline.setPos(fc)
        if self.applied_lpf_hz > 0:
            self.lpf_original_vline.setPos(self.applied_lpf_hz)
            self.lpf_original_vline.setVisible(True)
        else:
            self.lpf_original_vline.setVisible(False)

        # The low pass is always 2D (no surfaces, no reflections). In the glass-floor
        # themes the dotted cutoff lines start at the floor.
        reflect_theme = bool(THEME_STYLE[self.theme_key]["reflect"])
        surf = False
        self._lpf_surface = False
        self._lpf_marker_dx = 0.0
        mdx = mdy = 0.0
        lc = QtGui.QColor(THEME_STYLE[self.theme_key]["lpf"])
        self.lpf_cut_cur.setPen(pg.mkPen(lc, width=1.6, style=QtCore.Qt.DotLine))
        self._cut_state = (baseline, fc, self.applied_lpf_hz if self.applied_lpf_hz > 0 else None)
        self.update_cut_lines()
        self.lpf_marker.setData(x=[fc + mdx], y=[y_mark + mdy])
        self.lpf_marker_xy = (fc + mdx, y_mark + mdy)
        # Keep the marker annotation self-contained: cutoff, selected slope,
        # and whether the displayed setting has actually been applied.
        cutoff_applied = (not self._lpf_dirty and self.applied_lpf_hz > 0)
        marker_status = "CUTOFF APPLIED" if cutoff_applied else "CUTOFF NOT APPLIED"
        self.lpf_label.setColor("#35D49A" if cutoff_applied else "#FF4D4D")
        self.lpf_label.setText(
            f"-3 dB at {int(fc):,} Hz\n"
            f"Slope: {slope} dB/decade\n"
            f"{marker_status}"
        )
        if hasattr(self.lpf_label, "setAnchor"):
            self.lpf_label.setAnchor((1.0, 1.0) if fc > 0.65 * nyq else (0.0, 1.0))
        self.lpf_label.setPos(fc + mdx, y_mark + mdy)

        for item in items:
            if item is not self.lpf_original_vline or self.applied_lpf_hz > 0:
                if not item.isVisible():
                    item.setVisible(True)
        # Visibility per theme: the plain dotted lines belong to Monochromatic Yellow.
        self.lpf_cut_cur.setVisible(reflect_theme)
        self.lpf_cut_app.setVisible(reflect_theme and self.applied_lpf_hz > 0)
        if reflect_theme:
            self.lpf_vline.setVisible(False)
            self.lpf_original_vline.setVisible(False)

        self.lpf_curve_top = float(np.max(y))
        if self._fit_lpf_y:
            self._fit_lpf_y = False
            if scale_index in (0, 1, 2):
                top = self.lpf_curve_top * 1.1
                if self.plot.plotItem.vb.viewRange()[1][1] < top:
                    self.apply_y_range(top, 0.0)

    def set_lpf_msg(self, text, error=False, ok=False):
        colour = "#FF647C" if error else ("#35D49A" if ok else "#DCE7F4")
        self.lpf_msg.setText(text)
        self.lpf_msg.setStyleSheet(f"color: {colour}; font-weight: bold;")
    def update_lpf_labels(self):
        if not self.lpf_on.isChecked():
            self.lpf_on.setText("Low pass off")
            self.set_lpf_msg("")
        else:
            self.lpf_on.setText("Low pass on")
            if self._lpf_dirty or self.applied_lpf_hz <= 0:
                self.set_lpf_msg(f"{self.cutoff.value():,} Hz - press Apply", error=True)
            else:
                self.set_lpf_msg(
                    f"Applied {self.applied_lpf_hz:,} Hz, "
                    f"{self.applied_lpf_slope} dB/Dec", ok=True)
        self.lpf_on.updateGeometry()
        self.lpf_on.update()
    def set_lpf_available(self, avail):
        """The low pass can only be used while the PSoC is connected and streaming."""
        self._lpf_available = avail
        if not avail and self.lpf_on.isChecked():
            self.lpf_on.setChecked(False)
        self.lpf_box.setEnabled(avail)
        if not avail:
            self.update_lpf_labels()

    def lpf_toggle_changed(self, checked):
        if checked:
            self._fit_lpf_y = True
            self._lpf_dirty = True
            self.update_lpf_labels()
            self.refresh_lpf_overlay()
        else:
            self.applied_lpf_hz = 0
            self._lpf_pending = False
            self._lpf_dirty = False
            if self.reader:
                self.send_command("SET_LPF,0")
            self.update_lpf_labels()
            self.refresh_lpf_overlay()

    def on_lpf_params_changed(self, *_):
        """Edits change the preview only; nothing is sent until Apply cutoff."""
        nyq = self.fs / 2.0
        max_hz = max(LPF_MIN_HZ, int(nyq) - 1)
        self.cutoff.setRange(LPF_MIN_HZ, max_hz)
        if self.lpf_on.isChecked() and self._lpf_available:
            self._lpf_dirty = (
                self.cutoff.value() != self.applied_lpf_hz
                or self.slope.value() != self.applied_lpf_slope
            )
            self.update_lpf_labels()
            self.refresh_lpf_overlay()

    def apply_lpf(self):
        """Apply the pending cutoff and slope to the PSoC only on button click."""

        # Do not apply cutoff when LPF is disabled.
        if not self.lpf_on.isChecked():
            self.set_lpf_msg("Enable the low pass first.", error=True)
            return

        if not self.reader:
            self.set_lpf_msg("PSoC not connected.", error=True)
            return

        # Clear any previous error message.
        self.lpf_msg.setText("")

        max_hz = max(LPF_MIN_HZ, int(self.fs / 2.0) - 1)
        self.cutoff.setRange(LPF_MIN_HZ, max_hz)
        hz = max(LPF_MIN_HZ, min(self.cutoff.value(), max_hz))

        if hz != self.cutoff.value():
            self.cutoff.setValue(hz)

        slope = int(self.slope.value())
        self.applied_lpf_hz = hz
        self.applied_lpf_slope = slope
        self._lpf_dirty = False

        command = f"SET_LPF,{hz},{slope}"
        self.reader.command(command)

        self.status.setText(
            f"Applied cutoff {hz:,} Hz, {slope} dB/Dec"
        )

        self.update_lpf_labels()
        self.refresh_lpf_overlay()

    def current_window_id(self):
        data = self.window_combo.currentData()
        return int(data) if data is not None else DEFAULT_WINDOW_ID
    def window_name(self, win_id):
        for name, wid, _note in WINDOW_OPTIONS:
            if wid == win_id:
                return name
        return str(win_id)
    def set_window_ack(self, text, state="ok"):
        colour = {"ok": "#35D49A", "pending": "#FFB454"}[state]
        self.window_ack.setText(text)
        self.window_ack.setStyleSheet(f"color: {colour}; font-weight: bold;")
    def window_changed(self, *_):
        """Combo selection changed: show its note as tooltip only. Nothing is sent
        until the user presses Apply Window."""
        win_id = self.current_window_id()
        for _name, wid, note in WINDOW_OPTIONS:
            if wid == win_id:
                self.window_combo.setToolTip(note)    # the description is the tooltip
                break
        name = self.window_name(win_id)
        if win_id != self.applied_window_id:
            self.set_window_ack(f"{name} - press Apply", "pending")
        elif self.reader:
            self.set_window_ack(f"Applied {name}", "ok")
        else:
            self.set_window_ack(f"{name} - on Connect", "ok")
    def apply_window(self):
        win_id = self.current_window_id()
        name = self.window_name(win_id)
        self.applied_window_id = win_id
        if self.reader:
            self.send_command(f"SET_WIN,{win_id}")
            msg = f"Applied {name}"
        elif self.mode.currentText() == "Simulation":
            msg = f"Applied {name}"
        else:
            msg = f"{name} - on Connect"
        self.set_window_ack(msg, "ok")
        self.status.setText(msg)
        self.reset_peak_average()
        self.update_peak_summary()
    def set_ack(self, label, text, state="ok"):
        colour = {"ok": "#35D49A", "pending": "#FFB454", "error": "#FF647C"}[state]
        label.setText(text)
        label.setStyleSheet(f"color: {colour}; font-weight: bold;")
    # ---------------- sampling frequency ----------------
    def fs_selection_changed(self, *_):
        """Spin box edited: nothing is sent until Apply Fs (or Connect)."""
        hz = self.fs_spin.value()
        if hz != self.applied_fs_hz:
            self.set_ack(self.fs_ack, f"Fs {hz} Hz - press Apply", "pending")
        elif self.reader:
            self.set_ack(self.fs_ack, f"Applied Fs {hz} Hz", "ok")
        else:
            self.set_ack(self.fs_ack, f"Fs {hz} Hz - on Connect", "ok")
    # ---------------- amplitude correction ----------------
    def amp_selected_pct(self):
        return max(0.0, min(AMP_CORR_MAX_PCT, round(self.amp_spin.value() / AMP_CORR_STEP_PCT)
                            * AMP_CORR_STEP_PCT))
    def amp_selection_changed(self, *_):
        pct = self.amp_selected_pct()
        if abs(pct - self.applied_amp_pct) > 1e-9:
            self.set_ack(self.amp_ack, f"+{pct:.1f} % - press Apply", "pending")
        else:
            self.set_ack(self.amp_ack, f"Applied +{pct:.1f} %", "ok")
    def apply_amp_corr(self, *_):
        pct = self.amp_selected_pct()
        self.amp_spin.blockSignals(True)
        self.amp_spin.setValue(pct)
        self.amp_spin.blockSignals(False)
        self.applied_amp_pct = pct
        set_peak_boost_pct(pct)
        self.set_ack(self.amp_ack, f"Applied +{pct:.1f} %", "ok")
        self.reset_peak_average()            # the average restarts with the new boost
        self.update_peak_summary()
        self.update_accuracy(force=True)
        self.status.setText(f"Amplitude correction: +{pct:.1f} %")
    def amp_default_for_measurement(self):
        """Measurement on and Amplitude selected: the boost goes to the default of the
        chosen signal (Sin 7 %, Tri / Sqr 2 %) and is applied right away."""
        if not hasattr(self, "amp_spin") or not self.acc_box.isChecked():
            return
        if self.acc_what.currentText() != "Amplitude":
            return
        pct = AMP_CORR_BY_SIGNAL.get(self.acc_signal.currentText())
        if pct is None:
            return
        self.amp_spin.blockSignals(True)
        self.amp_spin.setValue(pct)
        self.amp_spin.blockSignals(False)
        self.apply_amp_corr()
    # ---------------- window mode / screenshot ----------------
    def win_mode_selection_changed(self, *_):
        want_full = self.win_mode_combo.currentData() == "full"
        if want_full != self.window_mode_full:
            self.set_ack(self.win_mode_msg,
                         ("Fullscreen" if want_full else "Maximized") + " - press Apply",
                         "pending")
        else:
            self.set_ack(self.win_mode_msg,
                         "Fullscreen window" if want_full else "Maximized window", "ok")
    def apply_win_mode(self, *_):
        """Two modes only: maximized window (the work area, below the title bar and
        above the task bar) and fullscreen (the whole screen). The mode in the
        drop-down is set every time Apply is pressed. The widths stay; the extra
        height of fullscreen goes to the live spectrum only."""
        self.set_window_mode(self.win_mode_combo.currentData() == "full")
    def set_window_mode(self, full):
        """Switch to fullscreen (True) or maximized (False) and make the Display mode
        box show exactly that, whether it was the Apply button, F11 or Esc."""
        self.window_mode_full = bool(full)
        idx = self.win_mode_combo.findData("full" if full else "max")
        if idx >= 0 and idx != self.win_mode_combo.currentIndex():
            self.win_mode_combo.blockSignals(True)       # no "press Apply" message
            self.win_mode_combo.setCurrentIndex(idx)
            self.win_mode_combo.blockSignals(False)
        self.show_in_mode()
        self.set_ack(self.win_mode_msg,
                     "Fullscreen window" if self.window_mode_full else "Maximized window", "ok")
    def toggle_fullscreen(self):
        """F11: maximized <-> fullscreen."""
        self.set_window_mode(not self.window_mode_full)
    def leave_fullscreen(self):
        """Esc: fullscreen -> maximized (nothing to do when already maximized)."""
        if self.window_mode_full:
            self.set_window_mode(False)
    def show_in_mode(self, initial=False):
        """Show the window in the selected mode."""
        self._fit_timer.stop()                        # a fit still waiting is obsolete
        if self.window_mode_full:
            self.setMinimumSize(0, 0)                 # release the fixed size
            self.setMaximumSize(16777215, 16777215)
            self.showFullScreen()
        else:
            if self.isFullScreen():
                self.showNormal()
            else:
                self.show()
            if initial:
                self.fit_work_area()                  # window just created: stable values
            # Leaving fullscreen: wait until Windows has finished restoring the window
            # (frame sizes are wrong during that moment, which made the window jump
            # around), then fit ONCE.
            self._fit_timer.start(350)
    def invisible_border(self):
        """Windows 10/11 draw the window 7 px inside its frame rectangle. Returns
        (left, top, right, bottom) of that invisible border in Qt units; (0, 0, 0, 0)
        when it cannot be found (other systems)."""
        try:
            import ctypes
            from ctypes import wintypes
            hwnd = int(self.winId())
            frame = wintypes.RECT()
            drawn = wintypes.RECT()
            ctypes.windll.user32.GetWindowRect(hwnd, ctypes.byref(frame))
            ctypes.windll.dwmapi.DwmGetWindowAttribute(
                hwnd, 9, ctypes.byref(drawn), ctypes.sizeof(drawn))   # EXTENDED_FRAME_BOUNDS
            k = max(1.0, float(self.devicePixelRatioF()))
            vals = ((drawn.left - frame.left) / k, (drawn.top - frame.top) / k,
                    (frame.right - drawn.right) / k, (frame.bottom - drawn.bottom) / k)
            # Windows 10/11 use 7 logical px on the left, right and bottom, none on top.
            # Anything else is a reading taken while the window is changing state.
            if all(5.0 <= vals[i] <= 10.0 for i in (0, 2, 3)) and vals[1] <= 2.0:
                return tuple(int(round(max(0.0, v))) for v in vals)
            return (7, 0, 7, 7)
        except Exception:
            pass
        return (0, 0, 0, 0)
    def max_frame_size(self):
        """Largest window (frame) Windows allows, in Qt units; None when unknown."""
        try:
            import ctypes
            get = ctypes.windll.user32.GetSystemMetrics
            k = max(1.0, float(self.devicePixelRatioF()))
            cx, cy = get(59) / k, get(60) / k          # SM_CXMAXTRACK, SM_CYMAXTRACK
            return (cx, cy) if cx > 0 and cy > 0 else None
        except Exception:
            return None
    def native_fit(self):
        """Windows: place the window exactly on the work area of its monitor with one
        SetWindowPos call. Everything is read from Windows itself (monitor work area,
        window rectangle, the invisible resize border), never from Qt's cached frame
        sizes, which are wrong for a moment after leaving fullscreen (that made the
        old code ask for a window 22 px too wide). Returns False when this is not
        possible (other systems), so the Qt based fit is used instead."""
        try:
            import ctypes
            from ctypes import wintypes
            user32, dwm = ctypes.windll.user32, ctypes.windll.dwmapi

            class MONITORINFO(ctypes.Structure):
                _fields_ = [("cbSize", wintypes.DWORD), ("rcMonitor", wintypes.RECT),
                            ("rcWork", wintypes.RECT), ("dwFlags", wintypes.DWORD)]
            user32.MonitorFromWindow.argtypes = [wintypes.HWND, wintypes.DWORD]
            user32.MonitorFromWindow.restype = wintypes.HANDLE
            user32.GetMonitorInfoW.argtypes = [wintypes.HANDLE, ctypes.POINTER(MONITORINFO)]
            user32.GetWindowRect.argtypes = [wintypes.HWND, ctypes.POINTER(wintypes.RECT)]
            user32.SetWindowPos.argtypes = [wintypes.HWND, wintypes.HWND, ctypes.c_int,
                                            ctypes.c_int, ctypes.c_int, ctypes.c_int,
                                            wintypes.UINT]
            dwm.DwmGetWindowAttribute.argtypes = [wintypes.HWND, wintypes.DWORD,
                                                  ctypes.c_void_p, wintypes.DWORD]
            hwnd = wintypes.HWND(int(self.winId()))
            info = MONITORINFO()
            info.cbSize = ctypes.sizeof(MONITORINFO)
            monitor = user32.MonitorFromWindow(hwnd, 2)          # MONITOR_DEFAULTTONEAREST
            if not monitor or not user32.GetMonitorInfoW(monitor, ctypes.byref(info)):
                return False
            work = info.rcWork                                   # screen without task bar
            rect, drawn = wintypes.RECT(), wintypes.RECT()
            user32.GetWindowRect(hwnd, ctypes.byref(rect))
            if dwm.DwmGetWindowAttribute(hwnd, 9, ctypes.byref(drawn),
                                         ctypes.sizeof(drawn)) != 0:
                drawn = rect                                     # no invisible border known
            bl, bt = drawn.left - rect.left, drawn.top - rect.top
            br, bb = rect.right - drawn.right, rect.bottom - drawn.bottom
            if not all(0 <= v <= 30 for v in (bl, bt, br, bb)):
                return False
            x, y = work.left - bl, work.top - bt
            w = (work.right - work.left) + bl + br
            h = (work.bottom - work.top) + bt + bb
            in_place = (abs(rect.left - x) <= 1 and abs(rect.top - y) <= 1
                        and abs(rect.right - rect.left - w) <= 1
                        and abs(rect.bottom - rect.top - h) <= 1
                        and self.minimumWidth() == self.maximumWidth())
            if not in_place:
                self.setMinimumSize(0, 0)
                self.setMaximumSize(16777215, 16777215)
                user32.SetWindowPos(hwnd, None, x, y, w, h, 0x0004 | 0x0010)  # NOZORDER|NOACTIVATE
                done = self.geometry()                           # Qt has been told by Windows
                self.setFixedSize(done.width(), done.height())   # not resizable by hand
            return True
        except Exception:
            return False
    def fit_work_area(self):
        """Maximized mode: the window fills the work area of its screen (the screen
        without the task bar) and cannot be resized by hand."""
        if self.window_mode_full or self.isFullScreen():
            return
        if self.native_fit():
            return
        self.fit_work_area_qt()
    def fit_work_area_qt(self):
        """Fit with Qt's own geometry calls (systems without the Windows API)."""
        screen = (self.screen() if hasattr(self, "screen") else None) \
            or QtWidgets.QApplication.primaryScreen()
        area = screen.availableGeometry()
        frame, inner = self.frameGeometry(), self.geometry()
        left, top = inner.left() - frame.left(), inner.top() - frame.top()
        right, bottom = frame.right() - inner.right(), frame.bottom() - inner.bottom()
        bl, bt, br, bb = self.invisible_border()
        # The frame may use the invisible border outside the work area.
        x = area.left() - bl + left
        y = area.top() - bt + top
        w = area.width() + bl + br - left - right
        h = area.height() + bt + bb - top - bottom
        # Windows refuses windows larger than its maximum tracking size (Qt then prints
        # "Unable to set geometry"): stay within it, centred on the work area.
        limit = self.max_frame_size()
        if limit:
            over_w = (w + left + right) - int(limit[0])
            if over_w > 0:
                w -= over_w
                x += over_w // 2
            over_h = (h + top + bottom) - int(limit[1])
            if over_h > 0:
                h -= over_h
        cur = self.geometry()
        if (abs(cur.x() - x) <= 1 and abs(cur.y() - y) <= 1
                and abs(cur.width() - w) <= 1 and abs(cur.height() - h) <= 1
                and self.minimumWidth() == self.maximumWidth()):
            return                                    # already in place: no more moves
        self.setMinimumSize(0, 0)
        self.setMaximumSize(16777215, 16777215)
        self.setGeometry(x, y, w, h)
        done = self.geometry()                        # what Windows really gave
        self.setFixedSize(done.width(), done.height())
    def required_scale(self):
        """Scale (< 1.0) at which every control fits this screen; 1.0 when it fits
        already. Measured with the PSoC boxes visible, the widest layout."""
        area = QtWidgets.QApplication.primaryScreen().availableGeometry()
        old = self.mode.currentText()
        old_what = self.acc_what.currentText()
        self.mode.setCurrentText("Serial (PSoC)")
        self.acc_what.setCurrentText("Amplitude")      # the widest Measurement row
        self.centralWidget().layout().activate()
        hint = self.minimumSizeHint()
        self.acc_what.setCurrentText(old_what)
        self.mode.setCurrentText(old)
        need_w, need_h = hint.width() + 20, hint.height() + 50    # window frame
        return min(1.0, area.width() / float(need_w), area.height() / float(need_h))
    def save_screenshot(self, *_):
        """Screenshot of the whole window contents (no title bar, no task bar): in
        fullscreen mode that is the whole screen. Saved as FFT_App_Capture_<date>_<time>.png
        in the Captures folder next to this program (created when missing)."""
        pix = self.grab()
        folder = os.path.join(app_dir(), "Captures")
        try:
            os.makedirs(folder, exist_ok=True)
        except OSError:
            folder = app_dir()
        path = os.path.join(folder, time.strftime("FFT_App_Capture_%Y-%m-%d_%H-%M-%S.png"))
        if pix.save(path, "PNG"):
            self.show_frames_message(f"{os.path.basename(path)} saved")
        else:
            self.show_frames_message("Capture not saved")
    def show_frames_message(self, text, seconds=3.0):
        """A short message in place of the Frames label (bottom right) for a few
        seconds; the Frames label then comes back."""
        self._frames_msg_until = time.monotonic() + seconds
        # room for the whole text, so it is never shortened with "..."
        self.frameslabel.setMinimumWidth(self.frameslabel.fontMetrics().horizontalAdvance(text) + 16)
        self.frameslabel.setText(text)
        self._frames_msg_timer.start(int(seconds * 1000))
    def end_frames_message(self):
        self._frames_msg_until = 0.0
        self.frameslabel.setMinimumWidth(0)
        self.frameslabel.setText(f"Frames: {self.frame_no:,}")
    # ---------------- ADC resolution / input type ----------------
    def selected_adc(self):
        return int(self.adc_bits_combo.currentData())
    def adc_text(self, bits):
        return f"{bits}-bit"
    def adc_selection_changed(self, *_):
        bits = self.selected_adc()
        text = self.adc_text(bits)
        if bits != self.applied_adc_bits:
            self.set_ack(self.adc_ack, f"{text} - press Apply", "pending")
        elif self.reader:
            self.set_ack(self.adc_ack, f"Applied {text}", "ok")
        else:
            self.set_ack(self.adc_ack, f"{text} - on Connect", "ok")
    def update_fs_limits(self, bits):
        """The highest Fs depends on the ADC resolution: switch the Fs table and the
        Fs box, and move the Fs down if it is above the new maximum."""
        set_supported_fs(bits)
        self.fs_spin.setRange(FS_MIN_HZ, FS_MAX_HZ)
        if int(self.fs_spin.value()) > FS_MAX_HZ:
            self.fs_spin.setValue(nearest_supported_fs(FS_MAX_HZ))
        if self.applied_fs_hz > FS_MAX_HZ:
            self.applied_fs_hz = int(self.fs_spin.value())
            self.set_ack(self.fs_ack, f"Fs lowered to {self.applied_fs_hz} Hz", "ok")
    def apply_adc(self):
        bits = self.selected_adc()
        self.applied_adc_bits = bits
        old_fs = self.applied_fs_hz
        self.update_fs_limits(bits)
        text = self.adc_text(bits)
        if not self.reader:
            self.set_ack(self.adc_ack, f"{text} - on Connect", "ok")
            return
        self.reader.adc_bits = bits                  # also used if START is repeated
        self.reader.command(f"SET_ADC,{bits}")
        self._adc_verify = bits
        if self.applied_fs_hz != old_fs:
            # The PSoC clamps Fs by itself; send the same value so the GUI agrees.
            hz = self.applied_fs_hz
            if self.lpf_on.isChecked() and self.applied_lpf_hz * 2 >= hz:
                self.lpf_on.setChecked(False)
            self.reader.fs_hz = hz
            QtCore.QTimer.singleShot(
                200, lambda hz=hz: self.reader and self.reader.command(f"SET_FS,{hz}"))
            self._fs_verify = hz
            self._fs_verify_frames = 0
            self._fs_wait_config = True
            self._fs_deadline = time.monotonic() + 5.0
        self.reset_peak_average()
        self.update_peak_summary()
        self.set_ack(self.adc_ack, f"Applied {text}", "ok")
        self.status.setText(f"Applied ADC {text}")
    def check_adc_report(self, cfg):
        """Compare the configuration packet with what was requested and show the input
        type the PSoC reports (single-ended or differential, fixed by its schematic)."""
        want = self._adc_verify
        got_bits = int(cfg.resolution_bits)
        self.applied_adc_bits = got_bits
        set_supported_fs(got_bits)
        self.fs_spin.setRange(FS_MIN_HZ, FS_MAX_HZ)
        mode = "diff" if int(cfg.coding) == 2 else "se"
        idx = self.adc_input_combo.findData(mode)
        if idx >= 0 and idx != self.adc_input_combo.currentIndex():
            self.adc_input_combo.setCurrentIndex(idx)
        self.adc_input_combo.setToolTip(
            f"Reported by the PSoC: {cfg.v_min_uv / 1e6:.3f} to {cfg.v_max_uv / 1e6:.3f} V")
        if want is None:
            return
        self._adc_verify = None
        idx = self.adc_bits_combo.findData(got_bits)
        if idx >= 0 and idx != self.adc_bits_combo.currentIndex():
            self.adc_bits_combo.blockSignals(True)
            self.adc_bits_combo.setCurrentIndex(idx)
            self.adc_bits_combo.blockSignals(False)
        got = self.adc_text(got_bits)
        if got_bits == want:
            self.set_ack(self.adc_ack, f"Applied {got}", "ok")
        else:
            self.set_ack(self.adc_ack, f"PSoC uses {got}", "error")
    def apply_fs(self):
        hz = int(self.fs_spin.value())
        self.applied_fs_hz = hz
        if not self.reader:
            self.set_ack(self.fs_ack, f"Fs {hz} Hz - on Connect", "ok")
            return
        # A low pass at or above the new Nyquist frequency cannot exist.
        if self.lpf_on.isChecked() and self.applied_lpf_hz * 2 >= hz:
            self.lpf_on.setChecked(False)      # sends SET_LPF,0
        self.reader.fs_hz = hz                 # also used if START is repeated
        self.reader.command(f"SET_FS,{hz}")
        self._fs_verify = hz
        self._fs_verify_frames = 0
        self._fs_wait_config = True            # judge only frames after the PSoC's restart
        self._fs_deadline = time.monotonic() + 5.0
        self.reset_peak_average()
        self.update_peak_summary()
        self.set_ack(self.fs_ack, f"Applied Fs {hz} Hz", "ok")
        self.status.setText(f"Applied Fs {hz} Hz")
    def check_adc_rate(self, measured_hz):
        """The PSoC measures the sample rate the ADCs really deliver (blocks per second
        times the FFT size). If it is far from Fs, the ADCs ignore triggers (Fs too high
        for this resolution): the real rate is half and every tone shows at double its
        frequency. Two bad reports in a row are shown next to the Fs."""
        want = self.applied_fs_hz
        if self.reader is None or want <= 0 or measured_hz <= 0 or self._fs_verify is not None:
            return
        pct = 100.0 * measured_hz / want
        if pct < 85.0 or pct > 115.0:
            self._rate_bad_count += 1
            if self._rate_bad_count >= 2:
                self.set_ack(self.fs_ack, f"ADC at {pct:.0f}% of Fs - lower Fs", "error")
        else:
            if self._rate_bad_count >= 2:
                self.set_ack(self.fs_ack, f"Applied Fs {want} Hz", "ok")
            self._rate_bad_count = 0
    def check_fs_report(self, reported):
        """Compare the Fs in the spectrum frames with what was requested.
        A few frames sent before the PSoC restarted may still arrive with the
        old Fs, so a mismatch is only reported after FS_VERIFY_FRAMES frames."""
        want = self._fs_verify
        if want is None:
            return
        if self._fs_wait_config:
            # Frames that were already on their way (PSoC buffers, the PC's serial buffer,
            # the GUI's own queue) still carry the old Fs. The PSoC sends its
            # configuration packet when it restarts with the new Fs: judge only what
            # comes after it.
            if time.monotonic() > self._fs_deadline:
                self._fs_verify = None
                self._fs_wait_config = False
                self.set_ack(self.fs_ack, "No answer from PSoC", "error")
            return
        if abs(int(reported) - want) <= 1:
            self._fs_verify = None
            self.set_ack(self.fs_ack, f"Applied Fs {want} Hz", "ok")
            return
        self._fs_verify_frames += 1
        if self._fs_verify_frames >= FS_VERIFY_FRAMES:
            self._fs_verify = None
            self.set_ack(self.fs_ack, f"PSoC reports Fs {int(reported)} Hz", "error")
            print(f"Requested {want} Hz, PSoC reports {int(reported)} Hz ")
    # ---------------- DC / FFT input mode ----------------
    def dc_mode_info(self, mode):
        for mid, name, processing, purpose in DC_MODES:
            if mid == mode:
                return name, processing, purpose
        return str(mode), "", ""
    def selected_dc_mode(self):
        data = self.dc_combo.currentData()
        return int(data) if data is not None else DEFAULT_DC_MODE
    def dc_selection_changed(self, *_):
        want = self.selected_dc_mode()
        name, processing, purpose = self.dc_mode_info(want)
        self.dc_combo.setToolTip(f"{processing}.\n{purpose}.")
        if want != self.dc_mode:
            self.set_ack(self.dc_ack, f"Mode {want} - press Apply", "pending")
        else:
            self.show_dc_active()
    def show_dc_active(self):
        if self.reader:
            self.set_ack(self.dc_ack, f"Applied Mode {self.dc_mode}", "ok")
        else:
            self.set_ack(self.dc_ack, f"Mode {self.dc_mode} - on Connect", "ok")
    def apply_dc(self):
        want = self.selected_dc_mode()
        name, _processing, _purpose = self.dc_mode_info(want)
        if not self.reader:
            # Not connected: remember it, it is sent with START on Connect.
            self.dc_mode = want
            self.show_dc_active()
            return
        self.reader.dc_mode = want             # also used if START is repeated
        self.reader.command(f"SET_DCMODE,{want}")
        self.dc_mode = want
        self.reset_peak_average()              # bin 0 means something else now
        self.update_peak_summary()
        self.show_dc_active()
        self.status.setText(f"DC mode applied: {name} (SET_DCMODE,{want})")
    # ---------------- TX decimation ----------------
    def tx_decimation(self):
        """Decimation in force for the data on screen (Simulation sends every frame)."""
        if self.mode.currentText() == "Serial (PSoC)":
            return max(1, int(self.applied_dec))
        return 1
    def display_every(self):
        """"Frames to display" chosen by the user: the graph shows 1 of every N frames
        that reach the PC (1 = every frame)."""
        return int(self.display_spin.current())
    def sim_timer_ms(self):
        """Simulation: one frame per timer tick, spaced like the frames would arrive from
        the PSoC at the simulated Fs, of which only 1 in N is shown: interval = N / frame
        rate (never shorter than the redraw safety limit)."""
        rate = max(1.0, expected_spectrum_rate(self.simfs.value()))
        interval_ms = 1000.0 * self.display_every() / rate
        return max(int(round(1000.0 / MAX_PLOT_FPS)), int(round(interval_ms)))
    def on_simfs_changed(self, *_):
        self.sync_display_option()      # the default follows the simulated Fs
    def restart_sim_timer(self, *_):
        if hasattr(self, "timer") and self.mode.currentText() == "Simulation":
            self.timer.start(self.sim_timer_ms())
    def display_key(self):
        """Which remembered choice is active: Simulation has its own, PSoC data one per theme."""
        return DISPLAY_SIM_KEY if self.mode.currentText() == "Simulation" else self.theme_key
    def on_display_changed(self, *_):
        """The user picked another "Frames to display". The choice counts frames that
        reach the PC; it is remembered for the active theme as frames of the spectrum
        stream (choice x TX decimation), so it can follow later decimation changes."""
        if self._display_sync:
            return
        self.display_target[self.display_key()] = self.display_every() * self.tx_decimation()
        self.restart_sim_timer()
    def sync_display_option(self):
        """Select the option that shows the active theme's target at the current TX
        decimation: with decimation D only 1 of D frames reaches the PC, so a target of
        1 in 10 becomes "1 in 2" at D = 5 and "every frame" at D = 10 (the closest
        listed option). The list itself never changes."""
        target = self.display_target[self.display_key()]
        if target is None:
            # Simulation default: about DISPLAY_SIM_REDRAWS_PER_S redraws per second at
            # the simulated Fs (62.5 frames/s at 8 kHz -> "1 in 2" = 31 redraws/s).
            wanted = expected_spectrum_rate(self.simfs.value()) / DISPLAY_SIM_REDRAWS_PER_S
        else:
            wanted = target / float(self.tx_decimation())
        self._display_sync = True
        try:
            self.display_spin.set_nearest(wanted)
        finally:
            self._display_sync = False
        self.restart_sim_timer()
    def plot_update_frames(self):
        """Frames per graph redraw: the chosen "Frames to display" (1 = every frame that
        reaches the PC). Simulation: every frame is drawn (the timer spaces them)."""
        if self.mode.currentText() == "Simulation":
            return 1.0
        return float(self.display_every())
    def peak_average_frames(self):
        """Frames in one "Top peaks" average (PEAK_AVERAGE_FRAMES / N, at least
        PEAK_AVERAGE_MIN_FRAMES). Simulation: every frame is its own block."""
        if self.mode.currentText() == "Simulation":
            return 1
        return max(PEAK_AVERAGE_MIN_FRAMES,
                   int(round(PEAK_AVERAGE_FRAMES / self.tx_decimation())))
    def dec_selection_changed(self, *_):
        n = int(self.dec_spin.value())
        if n != self.applied_dec:
            self.set_ack(self.dec_ack,
                         ("All frames" if n == 1 else f"1 of {n} frames") + " - press Apply",
                         "pending")
        else:
            self.show_dec_active()
    def show_dec_active(self):
        n = int(self.applied_dec)
        text = "all frames" if n == 1 else f"1 of {n} frames"
        if self.reader is None:
            self.set_ack(self.dec_ack, f"{text[0].upper()}{text[1:]} - on Connect", "ok")
        else:
            self.set_ack(self.dec_ack, f"Applied {text}", "ok")
    def apply_dec(self):
        n = int(self.dec_spin.value())
        self.applied_dec = n
        self.sync_display_option()          # "Frames to display" follows the decimation
        if self.reader:
            self.reader.tx_dec = n             # also used if START is repeated
            self.reader.command(f"SET_DEC,{n}")
            # Block sizes and pacing changed: start the averages again.
            self.reset_peak_average()
            self.update_peak_summary()
            self.status.setText(f"TX decimation applied: 1 of every {n} spectra (SET_DEC,{n})")
        self.show_dec_active()
        self.refresh_rate_label()
    def rate_cap(self):
        """The most spectra per second that are possible at the current Fs: floor(Fs / 128)."""
        return int(self.fs) // N
    def shown_psoc_rate(self):
        """Spectrum update rate reported by the PSoC, never shown above floor(Fs / 128)."""
        if self.psoc_rate is None:
            return None
        rate = int(self.psoc_rate)
        cap = self.rate_cap()
        return cap if (cap > 0 and rate > cap) else rate
    def refresh_rate_label(self):
        """Spectrum update rate, as measured and reported by the PSoC."""
        if self.mode.currentText() != "Serial (PSoC)" or self.psoc_rate is None:
            return
        self.ratelabel.setText(f"Spectrum update rate (PSoC): {self.shown_psoc_rate():,} /s")
    def update_pc_rate(self, frame_arrived=False):
        """Measure complete spectrum frames received by the PC per second."""
        now = time.perf_counter()

        if self._rx_t0 is None:
            if frame_arrived:
                self._rx_t0 = now
                self._rx_count = 1
            return

        if frame_arrived:
            self._rx_count += 1

        elapsed = now - self._rx_t0

        if elapsed >= 1.0:
            rate = self._rx_count / elapsed

            self.pcratelabel.setText(
                f"PC receive rate: {rate:,.1f} /s"
            )
            self.pc_rate = rate              # feeds the PC score
            self.refresh_performance()

            self._rx_t0 = now
            self._rx_count = 0
    def reset_pc_rate(self):
        self._rx_t0 = None
        self._rx_count = 0
        self.pc_rate = None
        self.pcratelabel.setText("PC receive rate: —")
        self.refresh_performance()
    def x_view_range(self):
        """Full spectrum with half a bin of room on the left and about one bin on
        the right (a bit more with a 3D theme, whose bars lean to the right), so the
        first and last bar / stem are completely visible."""
        bw = self.fs / N
        right = 0.45 * bw          # half a bar and a little air
        if THEME_STYLE[self.theme_key]["reflect"]:
            right += 0.008 * self.fs / 2.0      # the 3D bars lean to the right
        return (-0.5 * bw, self.fs / 2.0 + right)
    def apply_y_range(self, ytop, ybase=0.0):
        """Vertical range; with a reflecting theme the zero line sits a little above
        the bottom so the floor reflections have room."""
        margin = 0.30 if THEME_STYLE[self.theme_key]["reflect"] else 0.0
        self.plot.setYRange(ybase - margin * (ytop - ybase), ytop, padding=0)
    def reset_zoom(self):
        x0, x1 = self.x_view_range()
        self.plot.setXRange(x0, x1, padding=0)
        scale_index = self.scale.currentIndex()
        cfg = self.adc_config
        v_per_code = cfg.volts_per_code if cfg else None
        # Keep the low-pass line in view while it is shown.
        lpf_top = (self.lpf_curve_top or 0.0) * 1.1
        if scale_index == 0:  # Volts peak
            y = self.mags * v_per_code if v_per_code is not None else np.zeros_like(self.mags)
            self.apply_y_range(max(0.01, float(np.max(y)) * 1.15, lpf_top), 0.0)
        elif scale_index == 1:  # Volts RMS
            y = self.mags * v_per_code / np.sqrt(2) if v_per_code is not None else np.zeros_like(self.mags)
            self.apply_y_range(max(0.01, float(np.max(y)) * 1.15, lpf_top), 0.0)
        elif scale_index == 2:  # ADC counts
            self.apply_y_range(max(100, float(np.max(self.mags)) * 1.15, lpf_top), 0.0)
        else:  # dBFS
            self.apply_y_range(5, -120)
    def hrow(self, *parts):
        """One line of controls: strings become labels, ints become spacing. The
        value widget sits right beside its label; the free space is at the end."""
        h = QtWidgets.QHBoxLayout()
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(8)
        for part in parts:
            if isinstance(part, int):
                h.addSpacing(part)
            elif isinstance(part, str):
                h.addWidget(QtWidgets.QLabel(part))
            else:
                h.addWidget(part)
        h.addStretch(1)
        return h
    def pair_widget(self, text, widget, label_w=None, box_w=None):
        """Label + value box on a dark panel (like the Live spectrum controls). With
        label_w / box_w every panel gets the same size and the labels line up."""
        w = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(w)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(6)
        lab = QtWidgets.QLabel(text)
        if label_w:
            lab.setFixedWidth(label_w)
            lab.setAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
        h.addWidget(lab)
        if box_w:
            widget.setFixedWidth(box_w)
        h.addWidget(widget)
        if label_w and box_w:
            w.setFixedWidth(label_w + box_w + 6)
        return w
    def hspread(self, *groups):
        """Groups of controls spread over the whole width; inside a group each value
        widget sits right beside its label."""
        h = QtWidgets.QHBoxLayout()
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(8)
        for n, group in enumerate(groups):
            if n:
                h.addStretch(1)
            for part in group:
                h.addWidget(QtWidgets.QLabel(part) if isinstance(part, str) else part)
        return h
    def build_ui(self):
        rootw = QtWidgets.QWidget()
        self.setCentralWidget(rootw)
        root = QtWidgets.QVBoxLayout(rootw)
        # Tight outer margins / spacing: the height goes to the live spectrum.
        root.setContentsMargins(8, 2, 8, 4)
        root.setSpacing(2)
        conn = QtWidgets.QGroupBox("Input")
        cl = QtWidgets.QVBoxLayout(conn)
        cl.setContentsMargins(10, 7, 10, 7)
        cl.setSpacing(2)
        self.mode = ArrowComboBox()
        self.mode.addItems(["Simulation", "Serial (PSoC)"])
        self.mode.currentTextChanged.connect(self.mode_changed)
        self.port = ArrowComboBox()
        self.refresh = QtWidgets.QPushButton("Refresh")
        self.refresh.clicked.connect(self.refresh_ports)
        self.port.currentIndexChanged.connect(self.update_selected_port_controls)
        self.baud = ArrowComboBox()
        self.baud.addItems(["57600", "115200", "250000", "500000", "1000000", "2000000"])
        self.baud.setCurrentText("2000000")
        self.connect_btn = QtWidgets.QPushButton("Connect")
        self.connect_btn.clicked.connect(self.toggle_serial)
        self.connection_label = QtWidgets.QLabel("Not connected")
        self.connection_label.setStyleSheet("color: #FF647C; font-weight: bold;")
        lbl_mode = QtWidgets.QLabel("Mode")
        lbl_port = QtWidgets.QLabel("COM port")
        lbl_baud = QtWidgets.QLabel("Baud")
        self.conn_labels = {"Mode": lbl_mode, "COM port": lbl_port, "Baud": lbl_baud}
        cl.addLayout(self.hspread([lbl_mode, self.mode], [lbl_port, self.port, self.refresh],
                                  [lbl_baud, self.baud], [self.connect_btn],
                                  [self.connection_label]))
        # All control boxes sit in ONE grid, so boxes that are above each other have
        # exactly the same width. Columns: 0 = Sampling frequency / ADC, 1 = TX
        # decimation / low pass, 2 = DC mode / FFT window, 3 = Performance score /
        # Amplitude correction (Display mode above them).
        top = QtWidgets.QGridLayout()
        top.setContentsMargins(0, 0, 0, 0)
        top.setHorizontalSpacing(ROW_GAP)
        top.setVerticalSpacing(2)
        top.setColumnStretch(0, 400)
        top.setColumnStretch(1, 480)
        top.setColumnStretch(2, 576)
        top.setColumnStretch(3, 260)
        root.addLayout(top)
        top.addWidget(conn, 0, 0, 1, 3)      # Input: as wide as the first three columns
        sim = QtWidgets.QGroupBox("Simulation signal")
        self.sim_box = sim   # shown only in Simulation mode
        sv = QtWidgets.QVBoxLayout(sim)
        self.wave = ArrowComboBox()
        self.wave.addItems(["Single tone", "Two tones", "Three tones", "Tone + noise"])
        self.simfs = ArrowSpinBox()
        self.simfs.setRange(100, 1000000); self.simfs.setValue(8000); self.simfs.setSuffix(" Hz")
        self.simfs.valueChanged.connect(self.on_simfs_changed)    # simulated frame pace
        self.b1 = ArrowSpinBox()
        self.b1.setRange(0,63)
        self.b1.setValue(5)
        self.b2 = ArrowSpinBox()
        self.b2.setRange(0,63)
        self.b2.setValue(13)
        self.b3 = ArrowSpinBox()
        self.b3.setRange(0,63)
        self.b3.setValue(23)
        self.noise = ArrowSpinBox(); self.noise.setRange(0,500); self.noise.setValue(10); self.noise.setSuffix(" counts RMS")
        # Same panels as the Live spectrum controls: equal size, labels left-aligned
        # (also above each other), boxes wide enough for their text.
        def sp(text, widget):
            return self.pair_widget(text, widget, label_w=92, box_w=190)
        sv.addLayout(self.hspread([sp("Waveform", self.wave)], [sp("Fs", self.simfs)],
                                  [sp("Noise", self.noise)]))
        sv.addLayout(self.hspread([sp("Tone 1 bin", self.b1)], [sp("Tone 2 bin", self.b2)],
                                  [sp("Tone 3 bin", self.b3)]))
        top.addWidget(sim, 1, 0, 1, 4)
        # Every control group below has two lines at most: line 1 = label + value
        # right beside it + button, line 2 = one-line status text.
        lpf = QtWidgets.QGroupBox("PSoC digital LPF")
        self.lpf_box = lpf   # greyed out unless the PSoC is streaming data
        gl = QtWidgets.QVBoxLayout(lpf)
        self.lpf_on = ToggleSwitch("Low pass off")
        self.lpf_on.toggled.connect(self.lpf_toggle_changed)
        self.cutoff = ArrowSpinBox()
        self.cutoff.setRange(LPF_MIN_HZ, max(LPF_MIN_HZ, int(self.fs / 2) - 1))
        self.cutoff.setValue(1000)
        self.cutoff.setSuffix(" Hz")
        self.cutoff.setKeyboardTracking(False)    # typed value applies on Enter
        self.cutoff.valueChanged.connect(self.on_lpf_params_changed)
        self.slope = SlopeSpinBox()
        self.slope.valueChanged.connect(self.on_lpf_params_changed)
        self.apply_cutoff_btn = QtWidgets.QPushButton("Apply cutoff")
        self.apply_cutoff_btn.clicked.connect(self.apply_lpf)
        self.lpf_msg = ElidedLabel("")
        # Line 1: cutoff, slope, Apply. Line 2: the on/off switch and the message.
        gl.addLayout(self.hrow("Cutoff:", self.cutoff, 8, self.slope, 8,
                               self.apply_cutoff_btn))
        lpf_line2 = QtWidgets.QHBoxLayout()
        lpf_line2.setContentsMargins(0, 0, 0, 0)
        lpf_line2.setSpacing(10)
        lpf_line2.addWidget(self.lpf_on)
        lpf_line2.addWidget(self.lpf_msg, 1)
        gl.addLayout(lpf_line2)
        # Performance score (PSoC only): in the place of the former amplitude
        # correction box. The +3 % amplitude correction is now always on (PEAK_BOOST).
        perf_box = QtWidgets.QGroupBox("Performance score")
        self.perf_box = perf_box
        # Stands out from the other boxes: amber frame, warm dark fill, bright title.
        perf_box.setObjectName("perfBox")
        perf_box.setStyleSheet(
            "QGroupBox#perfBox { background-color: #33260A; border: 2px solid #FFC83D; }"
            "QGroupBox#perfBox::title { color: #FFD770; font-weight: bold; }")
        pv = QtWidgets.QVBoxLayout(perf_box)
        # Upper half: PSoC score (Fs x PSoC spectrum update rate). Lower half: PC score
        # (Fs x PC receive rate). A horizontal line divides the two.
        perf_font = QtGui.QFont(perf_box.font())
        perf_font.setPointSize(16)
        perf_font.setBold(True)
        def perf_value_label(tip):
            lab = QtWidgets.QLabel("—")
            lab.setAlignment(QtCore.Qt.AlignCenter)
            lab.setFont(perf_font)
            lab.setStyleSheet("color: #FFE27A; background: transparent;")
            glow = QtWidgets.QGraphicsDropShadowEffect(lab)
            glow.setBlurRadius(22)
            glow.setOffset(0, 0)
            glow.setColor(QtGui.QColor(255, 196, 40, 210))
            lab.setGraphicsEffect(glow)
            lab.setToolTip(tip)
            return lab
        self.perf_label = perf_value_label(
            "Fs x spectrum update rate of the PSoC, refreshed once per second.")
        self.perf_pc_label = perf_value_label(
            "Fs x PC receive rate (spectrum frames that reach the PC per second).")
        perf_line = QtWidgets.QFrame()
        perf_line.setFrameShape(QtWidgets.QFrame.HLine)
        perf_line.setFrameShadow(QtWidgets.QFrame.Plain)
        perf_line.setFixedHeight(2)
        perf_line.setStyleSheet("background-color: #FFC83D; border: none;")
        pv.addWidget(self.perf_label)
        pv.addWidget(perf_line)
        pv.addWidget(self.perf_pc_label)
        # FFT window selection (sent to the PSoC as "SET_WIN,<id>").
        win_box = QtWidgets.QGroupBox("FFT window")
        hw = QtWidgets.QVBoxLayout(win_box)
        self.window_combo = ArrowComboBox()
        for name, wid, _note in WINDOW_OPTIONS:
            self.window_combo.addItem(name, wid)
        self.window_combo.setCurrentIndex(
            self.window_combo.findData(DEFAULT_WINDOW_ID)
        )
        self.window_ack = ElidedLabel("")
        self.apply_window_btn = QtWidgets.QPushButton("Apply Window")
        self.apply_window_btn.clicked.connect(self.apply_window)
        self.window_combo.currentIndexChanged.connect(self.window_changed)
        # Window selector and Apply Window on one line, the message below.
        hw.addLayout(self.hrow("Window:", self.window_combo, 8, self.apply_window_btn))
        hw.addWidget(self.window_ack)
        # ADC configuration (sent to the PSoC as "SET_ADC,<bits>"): between
        # the LPF and the FFT window, shown in Serial mode only.
        adc_box = QtWidgets.QGroupBox("ADC configuration")
        self.adc_box = adc_box
        ga = QtWidgets.QVBoxLayout(adc_box)
        self.adc_bits_combo = ArrowComboBox()
        for bits in ADC_BITS_OPTIONS:
            self.adc_bits_combo.addItem(f"{bits}-bit", bits)
        self.adc_bits_combo.setCurrentIndex(self.adc_bits_combo.findData(DEFAULT_ADC_BITS))
        # Input type: only shows what the PSoC reports (it is fixed by the schematic).
        self.adc_input_combo = ArrowComboBox()
        for key, text in ADC_INPUT_OPTIONS:
            self.adc_input_combo.addItem(text, key)
        self.adc_input_combo.setEnabled(False)
        self.adc_input_combo.setToolTip("Set in the ADC settings of the PSoC schematic; "
                                        "shown as reported by the PSoC")
        self.apply_adc_btn = QtWidgets.QPushButton("Apply ADC")
        self.apply_adc_btn.clicked.connect(self.apply_adc)
        self.adc_ack = ElidedLabel("")
        self.adc_bits_combo.currentIndexChanged.connect(self.adc_selection_changed)
        arow = QtWidgets.QHBoxLayout()
        arow.setContentsMargins(0, 0, 0, 0)
        arow.setSpacing(8)
        arow.addWidget(QtWidgets.QLabel("Res:"))
        arow.addWidget(self.adc_bits_combo)
        arow.addSpacing(8)
        arow.addWidget(QtWidgets.QLabel("Input:"))
        arow.addWidget(self.adc_input_combo)
        arow.addSpacing(8)
        arow.addWidget(self.apply_adc_btn)
        arow.addStretch(1)
        ga.addLayout(arow)
        ga.addWidget(self.adc_ack)
        self.set_ack(self.adc_ack, "12-bit - on Connect", "ok")
        # Sampling frequency, DC mode and TX decimation (PSoC / Serial mode only).
        fs_box = QtWidgets.QGroupBox("Sampling frequency")
        fg = QtWidgets.QVBoxLayout(fs_box)
        self.fs_spin = FsSpinBox()
        self.fs_spin.setRange(FS_MIN_HZ, FS_MAX_HZ)
        self.fs_spin.setValue(DEFAULT_FS_HZ)
        self.fs_spin.setSuffix(" kHz")
        self.fs_spin.setKeyboardTracking(False)   # typed value applies on Enter
        self.fs_spin.valueChanged.connect(self.fs_selection_changed)
        self.apply_fs_btn = QtWidgets.QPushButton("Apply Fs")
        self.apply_fs_btn.clicked.connect(self.apply_fs)
        self.fs_ack = ElidedLabel("")
        fg.addLayout(self.hrow("Fs:", self.fs_spin, 14, self.apply_fs_btn))
        fg.addWidget(self.fs_ack)
        dc_box = QtWidgets.QGroupBox("DC / FFT input mode")
        self.dc_box = dc_box
        dg = QtWidgets.QVBoxLayout(dc_box)
        self.dc_combo = ArrowComboBox()
        for mid, name, processing, purpose in DC_MODES:
            self.dc_combo.addItem(name, mid)
            self.dc_combo.setItemData(self.dc_combo.count() - 1,
                                      f"{processing}.\n{purpose}.", QtCore.Qt.ToolTipRole)
        self.dc_combo.setCurrentIndex(self.dc_combo.findData(DEFAULT_DC_MODE))
        self.dc_combo.currentIndexChanged.connect(self.dc_selection_changed)
        self.apply_dc_btn = QtWidgets.QPushButton("Apply Mode")
        self.apply_dc_btn.clicked.connect(self.apply_dc)
        self.dc_ack = ElidedLabel("")
        dg.addLayout(self.hrow("Mode:", self.dc_combo, 14, self.apply_dc_btn))
        dg.addWidget(self.dc_ack)
        dec_box = QtWidgets.QGroupBox("TX decimation")
        eg = QtWidgets.QVBoxLayout(dec_box)
        self.dec_spin = ArrowSpinBox()
        self.dec_spin.setRange(1, TX_DEC_MAX)
        self.dec_spin.setValue(DEFAULT_TX_DEC)
        self.dec_spin.setPrefix("1 of ")
        self.dec_spin.setSuffix(" frames")
        self.dec_spin.setSpecialValueText("all frames")
        self.dec_spin.setKeyboardTracking(False)
        self.dec_spin.setToolTip(
            "TX decimation: the PSoC sends every spectrum (all frames) or only "
            "1 of every N spectra over the UART.")
        self.dec_spin.valueChanged.connect(self.dec_selection_changed)
        self.apply_dec_btn = QtWidgets.QPushButton("Apply Decimation")
        self.apply_dec_btn.clicked.connect(self.apply_dec)
        self.dec_ack = ElidedLabel("")
        eg.addLayout(self.hrow("Send:", self.dec_spin, 14, self.apply_dec_btn))
        eg.addWidget(self.dec_ack)
        # Display mode box (beside the Input box): maximized window or fullscreen,
        # chosen in the drop-down and set with Apply.
        mode_box = QtWidgets.QGroupBox("Display mode")
        self.mode_box = mode_box
        mg = QtWidgets.QVBoxLayout(mode_box)
        self.win_mode_combo = ArrowComboBox()
        self.win_mode_combo.addItem("Maximized", "max")
        self.win_mode_combo.addItem("Fullscreen", "full")
        self.win_mode_combo.currentIndexChanged.connect(self.win_mode_selection_changed)
        self.apply_win_mode_btn = QtWidgets.QPushButton("Apply")
        self.apply_win_mode_btn.clicked.connect(self.apply_win_mode)
        self.win_mode_msg = ElidedLabel("")
        mrow = QtWidgets.QHBoxLayout()
        mrow.setContentsMargins(0, 0, 0, 0)
        mrow.setSpacing(8)
        mrow.addWidget(self.win_mode_combo)
        mrow.addWidget(self.apply_win_mode_btn)
        mrow.addStretch(1)
        mg.addLayout(mrow)
        mg.addWidget(self.win_mode_msg)
        self.set_ack(self.win_mode_msg, "Maximized window", "ok")
        # Amplitude correction box (below the performance score, same width).
        amp_box = QtWidgets.QGroupBox("Amplitude correction")
        self.amp_box = amp_box
        ag = QtWidgets.QVBoxLayout(amp_box)
        self.amp_spin = ArrowDoubleSpinBox()
        self.amp_spin.setRange(0.0, AMP_CORR_MAX_PCT)
        self.amp_spin.setSingleStep(AMP_CORR_STEP_PCT)
        self.amp_spin.setDecimals(1)
        self.amp_spin.setPrefix("+")
        self.amp_spin.setSuffix(" %")
        self.amp_spin.setValue(AMP_CORR_DEFAULT_PCT)
        self.amp_spin.setKeyboardTracking(False)      # typed value applies on Enter
        self.amp_spin.setToolTip("Boost of the peaks, 0 to +10 % in steps of 0.5 %.\n"
                                 "With the measurement on and Amplitude selected it goes to "
                                 "7 % (Sin) or 2 % (Tri, Sqr) by itself.")
        self.amp_spin.valueChanged.connect(self.amp_selection_changed)
        self.apply_amp_btn = QtWidgets.QPushButton("Apply")
        self.apply_amp_btn.clicked.connect(self.apply_amp_corr)
        self.amp_ack = ElidedLabel("")
        ag.addLayout(self.hrow("Boost:", self.amp_spin, 8, self.apply_amp_btn))
        ag.addWidget(self.amp_ack)
        self.set_ack(self.amp_ack, f"Applied +{AMP_CORR_DEFAULT_PCT:.1f} %", "ok")
        # Grid placement: row 0 Input + Display mode, row 1 simulation signal,
        # row 2 Fs / TX decimation / DC mode / performance, row 3 ADC / low pass /
        # FFT window / amplitude correction (each box exactly as wide as the one above).
        top.addWidget(mode_box, 0, 3)
        top.addWidget(fs_box, 2, 0)
        top.addWidget(dec_box, 2, 1)
        top.addWidget(dc_box, 2, 2)
        top.addWidget(perf_box, 2, 3)
        top.addWidget(adc_box, 3, 0)
        top.addWidget(lpf, 3, 1)
        top.addWidget(win_box, 3, 2)
        top.addWidget(amp_box, 3, 3)
        # The PSoC-only boxes (the LPF, FFT window and amplitude correction work in
        # both modes).
        self.acq_container = VisibilityGroup(fs_box, dec_box, dc_box, perf_box, adc_box)
        self.acq_container.setVisible(False)   # Simulation is the start mode
        self.top_grid = top
        self.lpf_box = lpf
        self.win_box = win_box
        self.arrange_for_mode(True)            # Simulation is the start mode
        self.fs_selection_changed()
        self.dc_selection_changed()
        self.dec_selection_changed()
        self.window_changed()
        self.update_lpf_labels()

        pg.setConfigOptions(antialias=True)
        plotbox = QtWidgets.QGroupBox("Live spectrum")
        v = QtWidgets.QVBoxLayout(plotbox)
        toolbar = QtWidgets.QHBoxLayout()
        self.scale = ArrowComboBox()
        self.scale.addItems(["Volts peak", "Volts RMS", "ADC counts", "Decibels (dBFS)"])
        self.scale.currentIndexChanged.connect(self.update_plot)
        self.plot_style = ArrowComboBox()
        # Shown as "Bars"; the program keeps calling that style "Histogram" (item data).
        self.plot_style.addItem("Line", "Line")
        self.plot_style.addItem("Stem", "Stem")
        self.plot_style.addItem("Bars", "Histogram")
        self.plot_style.setCurrentIndex(self.plot_style.findData("Histogram"))
        self.plot_style.currentIndexChanged.connect(self.on_plot_style_changed)
        self.theme_combo = ArrowComboBox()
        for tkey, tname in THEMES:
            self.theme_combo.addItem(tname, tkey)
        self.theme_combo.setCurrentIndex(self.theme_combo.findData(THEME_MONO))
        self.theme_combo.currentIndexChanged.connect(self.on_theme_changed)
        self.reset_zoom_btn = QtWidgets.QPushButton("Reset Zoom")
        self.reset_zoom_btn.clicked.connect(self.reset_zoom)
        # Options of the three plot styles (only the one of the active style shows).
        self.sharpness = ArrowDoubleSpinBox()
        self.sharpness.setRange(0.00, 0.95)
        self.sharpness.setSingleStep(0.05)
        self.sharpness.setDecimals(2)
        self.sharpness.setValue(DEFAULT_SHARPNESS)
        self.sharpness.setToolTip(
            "Line plot peak sharpness: higher values produce sharper cusps.")
        self.sharpness.valueChanged.connect(self.update_plot)
        self.stem_thick = ValueListSpinBox(STEM_THICKNESS_OPTIONS, DEFAULT_STEM_THICKNESS, " px")
        self.stem_thick.valueChanged.connect(self.update_plot)
        self.div_spin = ValueListSpinBox(DIV_OPTIONS, DEFAULT_DIV, "", "0 (solid)")
        self.div_spin.setToolTip(
            "Divisions per 100 mV: every brick is 100 mV / divisions "
            "(5 -> 20 mV, 10 -> 10 mV). 0 = solid bars.")
        self.div_spin.valueChanged.connect(self.update_plot)
        self.hover_scale = ArrowComboBox()
        self.hover_scale.addItems(["Volts peak", "Volts RMS", "ADC counts", "Decibels (dBFS)"])
        self.hover_scale.currentIndexChanged.connect(self.update_hover_readout)
        self.display_spin = DisplayEverySpinBox()      # as wide as its longest text ("1 in 50")
        self.display_spin.setToolTip(
            "Frames to display: the graph is drawn for 1 of every N frames that reach the PC "
            "(every frame ... 1 in 50). When the TX decimation changes, this choice follows it "
            "so the graph keeps its pace. Each theme has its own default.")
        self.display_spin.valueChanged.connect(self.on_display_changed)
        self.hover_readout = ElidedLabel("")      # never widens the window
        self.hover_readout.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
        def pair(text, widget):
            w = QtWidgets.QWidget()
            h = QtWidgets.QHBoxLayout(w)
            h.setContentsMargins(0, 0, 0, 0)
            h.setSpacing(6)
            h.addWidget(QtWidgets.QLabel(text))
            h.addWidget(widget)
            return w
        self.opt_sharp = pair("Sharpness:", self.sharpness)
        self.opt_thick = pair("Thickness:", self.stem_thick)
        self.opt_div = pair("Divisions / 100 mV:", self.div_spin)
        # The option of the active style sits in a box as wide as the widest option, so
        # the controls after it never move when the style changes.
        opt_box = QtWidgets.QWidget()
        ol = QtWidgets.QHBoxLayout(opt_box)
        ol.setContentsMargins(0, 0, 0, 0)
        ol.setSpacing(0)
        opt_box.setFixedWidth(max(w.sizeHint().width()
                                  for w in (self.opt_sharp, self.opt_thick, self.opt_div)))
        for w in (self.opt_sharp, self.opt_thick, self.opt_div):
            ol.addWidget(w)
        ol.addStretch(1)
        # The hover readout gets all the room that is left; it is never shorter than the
        # longest text it can show: "320000.00 Hz | 2.048 Vpk".
        fm = self.hover_readout.fontMetrics()
        longest = "320000.00 Hz | 2.048 Vpk"
        text_w = fm.horizontalAdvance(longest) if hasattr(fm, "horizontalAdvance") else fm.width(longest)
        self.hover_readout.setMinimumWidth(text_w + 24)
        toolbar.setSpacing(8)
        toolbar.addWidget(pair("Scale:", self.scale))
        toolbar.addSpacing(18)
        toolbar.addWidget(pair("Style:", self.plot_style))
        toolbar.addSpacing(18)
        toolbar.addWidget(self.reset_zoom_btn)
        toolbar.addSpacing(18)
        toolbar.addWidget(opt_box)
        toolbar.addSpacing(18)
        toolbar.addWidget(pair("Frames to display:", self.display_spin))
        toolbar.addSpacing(18)
        toolbar.addWidget(self.hover_readout, 1)
        toolbar.addWidget(QtWidgets.QLabel("Hover:"))
        toolbar.addWidget(self.hover_scale)
        v.addLayout(toolbar)
        self.plot = pg.PlotWidget()
        # The graph takes whatever height is left; it may shrink to this size, so the
        # window is never forced taller than the screen (a large minimum made the
        # start-up scaling shrink everything).
        self.plot.setMinimumSize(300, 200)
        self.plot.setMouseEnabled(x=True, y=True)
        self.plot.enableAutoRange(x=False, y=False)
        self.plot.getAxis('left').enableAutoSIPrefix(False)
        self.plot.setBackground("#111821")
        self.plot.showGrid(x=True, y=True, alpha=0.25)
        self.plot.setLabel("bottom", "Frequency", units="Hz")
        self.plot.setLabel("left", "Amplitude", units="V peak")
        # Renderers for Line / Stem / Histogram share the same FFT data. The
        # Monochromatic Yellow theme uses the plain items below; the two other
        # themes use the 3D / gradient items (and mirrored copies for reflections).
        SPECTRUM_COLOR = self.SPECTRUM_COLOR
        self.curve = self.plot.plot(
            pen=pg.mkPen(SPECTRUM_COLOR, width=2)
        )
        self.stem_lines = pg.PlotDataItem(
            pen=pg.mkPen(SPECTRUM_COLOR, width=1),
            connect="finite"
        )
        self.plot.addItem(self.stem_lines)
        self.stem_markers = pg.ScatterPlotItem(
            size=6,
            brush=pg.mkBrush(SPECTRUM_COLOR),
            pen=pg.mkPen(SPECTRUM_COLOR)
        )
        self.plot.addItem(self.stem_markers)
        self.bar_graph = pg.BarGraphItem(
            x=np.arange(NBINS),
            height=np.zeros(NBINS),
            width=0.7,
            brush=pg.mkBrush(SPECTRUM_COLOR)
        )
        self.plot.addItem(self.bar_graph)
        # Reflections (drawn first), then a fade over them, then the real items.
        self.curve_refl = pg.PlotDataItem()
        self.bars_refl = BlockArtItem(reflect=True)
        self.stem_art_refl = StemArtItem()
        self.floor_item = GlassFloorItem()
        self.grid_item = GridItem(self.plot)
        self.bars_art = BlockArtItem(reflect=False)
        self.stem_art = StemArtItem()
        # Cutoff lines of the glass-floor themes: ordinary plot items (tight bounds, so
        # moving them leaves no traces) running from the floor up to the view top.
        self.lpf_cut_cur = pg.PlotDataItem(pen=pg.mkPen("#FFFFFF", width=1.6, style=QtCore.Qt.DotLine))
        self.lpf_cut_app = pg.PlotDataItem(pen=pg.mkPen("#FFFFFF", width=1.6, style=QtCore.Qt.DotLine))
        for item in (self.lpf_cut_cur, self.lpf_cut_app):
            item.setZValue(16)
            item.setVisible(False)
            self.plot.addItem(item)
        self._cut_state = None
        for item, z in ((self.grid_item, -20), (self.curve_refl, -8), (self.bars_refl, -8),
                        (self.stem_art_refl, -8),
                        (self.floor_item, -7), (self.bars_art, 1), (self.stem_art, 1)):
            item.setZValue(z)
            item.setVisible(item in (self.floor_item, self.grid_item))
            self.plot.addItem(item)
        # Numeric labels for each FFT bin (used in Stem and Histogram modes).
        self.value_labels = []
        self.hovered_bin = None
        label_font = QtGui.QFont()
        label_font.setPointSize(7)
        for _ in range(NBINS):
            label = pg.TextItem(
                text="",
                color="#e8edf2",
                anchor=(0.5, 1.0)
            )
            label.setFont(label_font)
            label.setZValue(5)      # value labels stay above the 3D bars
            label.setVisible(False)
            label.setAcceptedMouseButtons(QtCore.Qt.NoButton)
            self.plot.addItem(label)
            self.value_labels.append(label)
        # Low-pass response (shown only while the low pass is on): translucent
        # fill under the response, the response line, a dashed vertical line
        # through the whole graph at Fc and a big dot at the -3 dB point.
        LPF_COLOR = "#45C5FF"
        self.lpf_fill = pg.PlotCurveItem(
            pen=pg.mkPen(None), brush=pg.mkBrush(69, 197, 255, 70), fillLevel=0)
        self.lpf_curve = pg.PlotCurveItem(pen=pg.mkPen(LPF_COLOR, width=2.5))
        # Blue dotted line = editable/pending cutoff preview.
        self.lpf_vline = pg.InfiniteLine(
            pos=0, angle=90, movable=False,
            pen=pg.mkPen(LPF_COLOR, width=1.2, style=QtCore.Qt.DotLine))
        # White dotted line = cutoff currently applied to the PSoC.
        self.lpf_original_vline = pg.InfiniteLine(
            pos=0, angle=90, movable=False,
            pen=pg.mkPen("#FFFFFF", width=1.6, style=QtCore.Qt.DotLine))
        self.lpf_marker = pg.ScatterPlotItem(
            size=16, brush=pg.mkBrush(LPF_COLOR), pen=pg.mkPen("#FFFFFF", width=2))
        self.lpf_label = pg.TextItem(text="", color=LPF_COLOR, anchor=(0, 1.0))
        lpf_font = QtGui.QFont()
        lpf_font.setPointSize(9)
        lpf_font.setBold(True)
        self.lpf_label.setFont(lpf_font)
        # The fill sits below the spectrum bars so they stay fully visible.
        for item, z in ((self.lpf_fill, -10), (self.lpf_original_vline, 17),
                        (self.lpf_vline, 18), (self.lpf_curve, 19),
                        (self.lpf_marker, 21), (self.lpf_label, 22)):
            item.setZValue(z)
            item.setVisible(False)
            self.plot.addItem(item)
        v.addWidget(self.plot)
        # Grey veil with a bold message, shown over the plot in Serial mode
        # whenever no PSoC data is being displayed.
        self.plot_overlay = QtWidgets.QLabel(self.plot.viewport())
        self.plot_overlay.setAlignment(QtCore.Qt.AlignCenter)
        self.plot_overlay.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)
        self.plot_overlay.setStyleSheet(
            "background-color: rgba(17, 24, 33, 175); color: #AEBBCB;")
        self.plot_overlay.hide()
        self.plot.viewport().installEventFilter(self)
        # Independent scale selector and peak summary below the graph.
        peaks_row = QtWidgets.QHBoxLayout()
        peaks_row.addWidget(QtWidgets.QLabel("Top peaks:"))
        self.peak_scale = ArrowComboBox()
        self.peak_scale.addItems(["Volts peak", "Volts RMS", "ADC counts", "Decibels (dBFS)"])
        self.peak_scale.currentIndexChanged.connect(self.update_peak_summary)
        peaks_row.addWidget(self.peak_scale)
        self.peak_summary = QtWidgets.QLabel("—")
        self.peak_summary.setWordWrap(True)
        # Two lines at most; ignoring its text width keeps the row from forcing a
        # tall minimum window height (a wrapped label asks for more lines at small widths).
        _ls = self.peak_summary.fontMetrics().lineSpacing()
        self.peak_summary.setSizePolicy(QtWidgets.QSizePolicy.Ignored,
                                        QtWidgets.QSizePolicy.Preferred)
        self.peak_summary.setMinimumHeight(30)
        self.peak_summary.setMaximumHeight(2 * _ls + 6)
        peaks_row.addWidget(self.peak_summary, 1)
        peaks_row.addWidget(QtWidgets.QLabel("Theme:"))
        peaks_row.addWidget(self.theme_combo)
        # Screenshot button (like the save icon of a matplotlib figure) and its key F12.
        self.shot_btn = QtWidgets.QToolButton()
        self.shot_btn.setIcon(make_save_icon())
        self.shot_btn.setIconSize(QtCore.QSize(20, 20))
        self.shot_btn.setFixedSize(30, 30)
        self.shot_btn.setFocusPolicy(QtCore.Qt.NoFocus)
        self.shot_btn.setToolTip("Save a screenshot of the window (F12)")
        self.shot_btn.clicked.connect(self.save_screenshot)
        self.shot_shortcut = QtWidgets.QShortcut(QtGui.QKeySequence("F12"), self)
        self.shot_shortcut.activated.connect(self.save_screenshot)
        # F11 toggles fullscreen, Esc goes back to the maximized window.
        self.full_shortcut = QtWidgets.QShortcut(QtGui.QKeySequence("F11"), self)
        self.full_shortcut.activated.connect(self.toggle_fullscreen)
        self.esc_shortcut = QtWidgets.QShortcut(QtGui.QKeySequence("Esc"), self)
        self.esc_shortcut.activated.connect(self.leave_fullscreen)
        self.win_mode_combo.setToolTip("F11: fullscreen on / off     Esc: back to maximized")
        self.apply_win_mode_btn.setToolTip("F11: fullscreen on / off     Esc: back to maximized")
        peaks_row.addSpacing(6)
        peaks_row.addWidget(self.shot_btn)
        v.addLayout(peaks_row)
        # Show a value label only while hovering over a vertical bar.
        self.plot.scene().sigMouseMoved.connect(self.on_plot_mouse_moved)
        # ---- Accuracy measurement: ONE line, switched on with the check box in its
        # title. Unchecked: greyed out, no output, nothing is computed. PSoC mode only.
        acc_box = QtWidgets.QGroupBox("Measuremet")
        acc_box.setCheckable(True)
        acc_box.setChecked(False)
        acc_box.setToolTip("Tick to measure the frequency or the amplitude of the received spectrum.")
        self.acc_box = acc_box
        acc_line = QtWidgets.QHBoxLayout(acc_box)
        acc_line.setContentsMargins(12, 11, 12, 8)
        acc_line.setSpacing(8)
        self.acc_what = ArrowComboBox()
        self.acc_what.addItems(ACC_WHAT)
        self.acc_what.setCurrentText("Frequency")
        self.acc_what.setToolTip("Frequency: estimate the fundamental from the strongest bins.\n"
                                 "Amplitude: measure the amplitude of a chosen harmonic.")
        self.acc_mode = ArrowComboBox()
        self.acc_mode.addItems(ACC_AMP_MODES)
        self.acc_mode.setCurrentText("Raw bin")
        self.acc_mode.setToolTip(
            "Raw bin: the strongest received bin at the harmonic, compared with the value\n"
            "that bin should show for this window and bin offset (scalloping loss included).\n"
            "Interpolated: the bins around the harmonic combined with the window's shape,\n"
            "compared with the true amplitude of the harmonic.")
        self.acc_signal = ArrowComboBox()
        self.acc_signal.addItems(ACC_SIGNALS)
        self.acc_signal.setCurrentText("Sin")
        self.acc_freq = ArrowDoubleSpinBox()
        self.acc_freq.setRange(0.1, 1_000_000.0)
        self.acc_freq.setDecimals(1)
        self.acc_freq.setValue(1000.0)
        self.acc_freq.setSuffix(" Hz")
        self.acc_amp = ArrowDoubleSpinBox()
        self.acc_amp.setRange(0.0, 10.0)
        self.acc_amp.setDecimals(3)
        self.acc_amp.setValue(0.5)
        self.acc_amp.setSuffix(" V")
        self.acc_offset = ArrowDoubleSpinBox()
        self.acc_offset.setRange(0.0, 10.0)
        self.acc_offset.setDecimals(3)
        self.acc_offset.setValue(1.024)
        self.acc_offset.setSuffix(" V")
        self.acc_harm = ArrowComboBox()
        # Frequency mode: the frequency fed to the PSoC input, 0 ... Fs/2 (the maximum
        # follows the sampling frequency, see acc_fm_update_limit).
        self.acc_fm_freq = ArrowDoubleSpinBox()
        self.acc_fm_freq.setRange(0.0, 160_000.0)
        self.acc_fm_freq.setDecimals(1)
        self.acc_fm_freq.setValue(1000.0)
        self.acc_fm_freq.setSuffix(" Hz")
        self.acc_fm_freq.setFixedWidth(128)
        self.acc_fm_freq.setToolTip("Frequency of the input signal, 0 to Fs/2. The error compares "\
                                    "the measured frequency with this value.")
        for spin in (self.acc_freq, self.acc_amp, self.acc_offset, self.acc_fm_freq):
            spin.setKeyboardTracking(False)          # typed value applies on Enter
        # Widths chosen so that the Amplitude row (the widest) fits a 1920 px screen.
        self.acc_what.setFixedWidth(124)
        self.acc_mode.setFixedWidth(132)
        self.acc_signal.setFixedWidth(74)
        self.acc_freq.setFixedWidth(128)
        self.acc_amp.setFixedWidth(102)
        self.acc_offset.setFixedWidth(102)
        self.acc_harm.setFixedWidth(108)
        self.acc_signal.setToolTip("Input signal: DC, sine, triangle or square wave.")
        self.acc_freq.setToolTip("Frequency of the input signal (the fundamental).")
        self.acc_amp.setToolTip("Peak amplitude of the signal (0 to peak); for DC the DC level.")
        self.acc_offset.setToolTip("DC level the signal rides on (0 V to 2.048 V ADC range: "
                                   "about 1.024 V). Used for the reference (DC modes, clipping).")
        self.acc_harm.setToolTip("Harmonic to measure. Triangle and square waves only have odd "
                                 "harmonics: f, 3f, 5f, 7f.")
        def acc_pair(text, widget):
            panel = QtWidgets.QWidget()
            h = QtWidgets.QHBoxLayout(panel)
            h.setContentsMargins(0, 0, 0, 0)
            h.setSpacing(6)
            label = QtWidgets.QLabel(text)
            h.addWidget(label)
            h.addWidget(widget)
            return panel, label
        def result_label(width):
            lab = QtWidgets.QLabel("")
            lab.setMinimumWidth(width)
            lab.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            lab.setStyleSheet("font-weight: bold; color: #E6F4FF;")
            return lab
        self.acc_expected = result_label(78)
        self.acc_estimated = result_label(78)
        self.acc_error = result_label(66)
        self.acc_info = ElidedLabel("")
        self.acc_info.setStyleSheet("color: #9FB2C8;")
        self.p_sig, _l = acc_pair("Signal", self.acc_signal)
        self.p_frq, self.acc_freq_text = acc_pair("Freq", self.acc_freq)
        self.p_ffrq, _l = acc_pair("Freq", self.acc_fm_freq)
        self.p_amp, self.acc_amp_text = acc_pair("Amp", self.acc_amp)
        self.p_off, self.acc_offset_text = acc_pair("DC", self.acc_offset)
        self.p_har, _l = acc_pair("Harmonic", self.acc_harm)
        self.p_exp, self.acc_expected_text = acc_pair("Expected", self.acc_expected)
        self.p_est, self.acc_estimated_text = acc_pair("Measured", self.acc_estimated)
        self.p_err, _l = acc_pair("Error", self.acc_error)
        # What to measure | inputs ........ results (Amplitude: pushed to the right edge)
        # Frequency: nothing to enter, so only the measured frequency and a short note.
        # Use a layout stretch between inputs and results; an empty QWidget here
        # was being painted as an unwanted black rectangle.
        acc_line.addWidget(self.acc_what)
        acc_line.addWidget(self.acc_mode)
        acc_line.addSpacing(10)
        # Frequency mode: the "Mode" box is hidden, so this spacer (switched in
        # on_acc_what_changed) keeps the input where Amplitude mode's first input sits.
        acc_line.addSpacing(0)
        self._fm_spacer_index = acc_line.count() - 1
        self._acc_line = acc_line
        acc_line.addWidget(self.p_ffrq)                  # Frequency mode input
        left_panels = (self.p_sig, self.p_frq, self.p_amp, self.p_off, self.p_har)
        for i, panel in enumerate(left_panels):
            acc_line.addWidget(panel)
            # Use some of the former empty space before Expected to separate
            # the input fields more evenly, while keeping results right-aligned.
            if i < len(left_panels) - 1:
                acc_line.addSpacing(8)
        acc_line.addStretch(1)
        for panel in (self.p_exp, self.p_est, self.p_err):
            acc_line.addWidget(panel)
        acc_line.addWidget(self.acc_info, 1)
        root.addWidget(acc_box)
        acc_box.setVisible(False)               # Simulation is the start mode
        self._acc_key = None
        self._acc_result = None
        acc_box.toggled.connect(self.on_acc_enabled)
        self.acc_what.currentIndexChanged.connect(self.on_acc_what_changed)
        self.acc_mode.currentIndexChanged.connect(self.update_accuracy)
        self.acc_signal.currentIndexChanged.connect(self.on_acc_signal_changed)
        for spin in (self.acc_freq, self.acc_amp, self.acc_offset, self.acc_fm_freq):
            spin.valueChanged.connect(self.update_accuracy)
        self.acc_harm.currentIndexChanged.connect(self.update_accuracy)
        self.on_acc_signal_changed()
        self.on_acc_what_changed()
        root.addWidget(plotbox, 1)
        row = QtWidgets.QHBoxLayout()
        # Elided labels: a long message can no longer push the window past the screen.
        self.status = ElidedLabel("Simulation running")
        self.adclabel = ElidedLabel("ADC: Simulation 12-bit, 0–2.048 V")
        self.fslabel = ElidedLabel("Fs: 8,000 Hz")
        self.ratelabel = ElidedLabel("Spectrum update rate: —")
        self.pcratelabel = ElidedLabel("PC receive rate: —")
        self.pcratelabel.setToolTip("Spectrum frames that reach the PC per second "
                                    "(counted over 1-second windows).")
        self.frameslabel = ElidedLabel("Frames: 0")
        # Message | ADC | Fs | spectrum update rate (PSoC) | PC receive rate | frames.
        # The widths are the stretch numbers below; the gap between two labels is the
        # layout spacing (default) plus STATUS_EXTRA_GAP after the ADC, Fs and rate labels.
        STATUS_EXTRA_GAP = 18
        for w, stretch in ((self.status, 24), (self.adclabel, 15), (self.fslabel, 8),
                           (self.ratelabel, 18), (self.pcratelabel, 13), (self.frameslabel, 8)):
            row.addWidget(w, stretch)
            if w in (self.adclabel, self.fslabel, self.ratelabel):
                row.addSpacing(STATUS_EXTRA_GAP)
        root.addLayout(row)
        self.status_row = row
        # Fs value in a dark (black) box. The selector keeps the tooltip unaffected.
        self.fslabel.setObjectName("fsBox")
        self.fslabel.setStyleSheet(
            "QLabel#fsBox { background-color: #05080C; border: 1px solid #2A3B50;"
            " border-radius: 4px; padding: 1px 6px; }")
        self.update_status_row_layout()
        self.set_serial_controls(False)
        x0, x1 = self.x_view_range()
        self.plot.setXRange(x0, x1, padding=0)
        self.plot.setYRange(0, 0.01, padding=0)
        self.apply_theme()
        self.show_style_options()
        self.plot.plotItem.vb.sigRangeChanged.connect(self.update_zoom_text_sizes)
        self.plot.plotItem.vb.sigRangeChanged.connect(self.on_view_changed_lpf)
        self.update_zoom_text_sizes()
    def set_serial_controls(self, enabled):
        """Enable (Serial mode) or grey out (Simulation) COM port, baud rate,
        Refresh, Connect and the connection indicator."""
        for w in [self.conn_labels["COM port"], self.conn_labels["Baud"]]:
            w.setEnabled(enabled)
        self.update_selected_port_controls()
        self.refresh_connection_label()
        self.update_plot_overlay()
        self.refresh_lpf_overlay()
    def refresh_ports(self):
        """Rescan the PC for serial ports (e.g. after plugging in the board).
        It only refills the COM-port list; it never touches an open link."""
        previous = self.port.currentData()
        self.port.clear()
        self.port_descriptions = {}
        ports = list(list_ports.comports())
        for p in ports:
            description = p.description or ""
            self.port_descriptions[p.device] = description
            self.port.addItem(f"{p.device} — {description}", p.device)
        if not ports:
            self.port.addItem("No serial ports found", "")
        idx = self.port.findData(previous)
        if idx >= 0:
            self.port.setCurrentIndex(idx)
        self.update_selected_port_controls()

    def selected_port_is_bluetooth(self):
        port = self.port.currentData()
        description = self.port_descriptions.get(port, "")
        return "bluetooth" in description.lower()

    def update_selected_port_controls(self):
        serial_mode = self.mode.currentText() == "Serial (PSoC)"
        bluetooth = self.selected_port_is_bluetooth()
        connected = self.reader is not None
        self.baud.setEnabled(serial_mode and not bluetooth and not connected)
        self.connect_btn.setEnabled(serial_mode and not bluetooth or connected)
        # Keep Refresh and port selection available in Serial mode.
        self.port.setEnabled(serial_mode and not connected)
        self.refresh.setEnabled(serial_mode and not connected)

    def reset_peak_average(self):
        """Start a new 60-frame average (new session, window or sampling rate)."""
        self.peak_mags = np.zeros(NBINS)
        self.peak_accum = np.zeros(NBINS)
        self.peak_count = 0
    def reset_session(self):
        self.frame_no = 0
        self.last_time = None
        self.rate = 0.0
        self.mags = np.zeros(NBINS)
        self.fs = self.simfs.value()
        self.frameslabel.setText("Frames: 0")
        self.ratelabel.setText("Spectrum update rate: —")
        self.reset_pc_rate()
        self.reset_peak_average()
        self.update_plot()
        self.update_peak_summary()
    def update_status_row_layout(self):
        """Bottom row. Serial mode: normal widths. Simulation mode: the message is
        short, so the ADC label takes width from the message label and moves left;
        message + ADC keep the same total, so Fs, update rate and frames stay put."""
        sim = self.mode.currentText() == "Simulation"
        self.status_row.setStretchFactor(self.status, 19 if sim else 24)
        self.status_row.setStretchFactor(self.adclabel, 20 if sim else 15)
    def arrange_for_mode(self, sim):
        """Simulation: only the Simulation signal and the FFT window, side by side (no
        low pass, no amplitude correction). Serial: the full control grid."""
        g = self.top_grid
        g.removeWidget(self.sim_box)
        g.removeWidget(self.win_box)
        if sim:
            g.addWidget(self.sim_box, 1, 0, 1, 2)
            g.addWidget(self.win_box, 1, 2, 1, 2)
        else:
            g.addWidget(self.sim_box, 1, 0, 1, 4)
            g.addWidget(self.win_box, 3, 2)
        self.lpf_box.setVisible(not sim)
        self.amp_box.setVisible(not sim)
    def mode_changed(self, text):
        self.arrange_for_mode(text == "Simulation")
        # Simulation controls are only relevant in Simulation mode; hiding the
        # box lets the other groups move up and the live spectrum grow.
        self.sim_box.setVisible(text == "Simulation")
        self.acq_container.setVisible(text != "Simulation")
        self.adc_box.setVisible(text != "Simulation")
        self.acc_box.setVisible(text != "Simulation")
        self.stop_serial()
        self.connect_btn.setText("Connect")
        self.reset_session()
        self.sync_display_option()          # Simulation has no TX decimation
        if text == "Simulation":
            self.dc_mode = DC_MODE_MIDPOINT    # the simulator uses the old convention
            self.adc_config = ADCConfig(
                resolution_bits=12, coding=0,
                v_min_uv=0, v_max_uv=2_048_000,
                code_min=0, code_max=4095
            )
            self.serial_config_received = True
            self.adclabel.setText("ADC: Simulation 12-bit, 0–2.048 V")
            self.timer.start(self.sim_timer_ms())
            self.status.setText("Simulation running")
            self.set_serial_controls(False)
        else:
            self.timer.start(200)
            self.dc_mode = self.selected_dc_mode()
            self.adc_config = None
            self.serial_config_received = False
            self.adclabel.setText("ADC: Awaiting configuration")
            self.status.setText("Select COM port and press Connect")
            self.set_serial_controls(True)
        self.update_selected_port_controls()
        self.update_status_row_layout()
        self.update_accuracy(force=True)
        self.refresh_performance()
    def periodic_update(self):
        self.update_pc_rate()
        if self.mode.currentText() == "Simulation":
            self.simulate()
        elif self.reader:
            if self.last_serial_frame_time is None:
                if self.adc_config is None:
                    # Keep the more specific waiting state visible.
                    waited = (time.perf_counter() - self.connect_started) if self.connect_started else 0.0
                    if "Serial error" not in self.status.text():
                        if waited > 4.0:
                            self.status.setText("No response from PSoC - check baudrate and try again")
                        else:
                            self.status.setText("Waiting for ADC configuration / PSoC data...")
            else:
                age = time.perf_counter() - self.last_serial_frame_time
                # With TX decimation N a frame arrives only every N*128/Fs s.
                interval = self.tx_decimation() * N / max(self.fs, 1)
                if age > max(1.5, 3.0 * interval + 0.5):
                    self.status.setText("No data / connection lost")
        self.update_plot_overlay()
    def simulate(self):
        fs = self.simfs.value()
        bins = [self.b1.value()]
        wave_index = self.wave.currentIndex()
        if wave_index == 1:       # Two tones
            bins.append(self.b2.value())
        elif wave_index == 2:     # Three tones
            bins.extend([self.b2.value(), self.b3.value()])
        # Index 3 is one tone plus noise.
        amps = [900.0,550.0,350.0]
        idx = np.arange(N)
        x = np.zeros(N)
        for a, b in zip(amps, bins):
            if b == 0:
                x += a
            else:
                x += a * np.sin(2*np.pi*b*idx/N)
        if self.wave.currentIndex() == 3:
            x += np.random.normal(0,self.noise.value(),N)
        # Apply the selected FFT window and correct for its coherent gain,
        # mirroring what the PSoC firmware does.
        w = window_coeffs(self.applied_window_id)
        gain = float(np.sum(w))
        X = np.fft.rfft(x * w)
        mag = np.abs(X)*(2.0/gain)
        mag[0] = abs(X[0])/gain
        mag[-1] = abs(X[-1])/gain
        self.accept_frame(Frame(self.frame_no + 1, fs, np.clip(np.rint(mag), 0, 65535)))
    def handle_serial_event(self, event):
        event_type, payload = event
        if event_type == "config":
            if self._fs_verify is not None and self._fs_wait_config:
                self._fs_wait_config = False        # the PSoC has restarted
                self._fs_verify_frames = 0
            self.adc_config = payload
            self.serial_config_received = True
            self.adclabel.setText(
                f"ADC: {payload.resolution_bits}-bit, "
                f"{payload.v_min_uv/1e6:.3f} to {payload.v_max_uv/1e6:.3f} V"
            )
            self.check_adc_report(payload)
            self.status.setText("ADC configuration received; waiting for spectrum...")
        elif event_type == "frame":
            if not self.serial_config_received:
                self.status.setText("Spectrum received, but ADC configuration is missing")
                return
            self.last_serial_frame_time = time.perf_counter()
            self.accept_frame(payload)
            self.update_plot_overlay()
        elif event_type == "sample_rate":
            self.check_adc_rate(int(payload))
        elif event_type == "rate":
            # Spectrum update rate measured on the PSoC itself (once per second).
            if self.reader is not None:
                self.psoc_rate = int(payload)
                self.refresh_rate_label()
                self.refresh_performance()
    def accept_frame(self, frame):
        now = time.perf_counter()
        if self.last_time is not None:
            dt = now - self.last_time
            if dt > 0:
                inst = 1.0 / dt
                self.rate = inst if self.frame_no == 0 else 0.8 * self.rate + 0.2 * inst
        self.last_time = now
        self.frame_no += 1
        self.update_pc_rate(frame_arrived=True)
        fs_changed = int(frame.fs_hz) != self.fs
        if fs_changed:
            self.reset_peak_average()      # bins mean something else now
        self.fs = int(frame.fs_hz)
        if fs_changed:                     # the Fs / 128 limit of the rates moved
            self.refresh_rate_label()
            self.refresh_performance()
        if self.mode.currentText() == "Serial (PSoC)":
            self.check_fs_report(frame.fs_hz)
        self.cutoff.setRange(LPF_MIN_HZ, max(LPF_MIN_HZ, int(self.fs / 2) - 1))
        self.mags = np.asarray(frame.magnitudes, dtype=float)
        if self.mode.currentText() == "Serial (PSoC)":
            self.mags = boost_peaks(self.mags)       # amplitude correction, always on (+3 %)
        self.fslabel.setText(f"Fs: {self.fs:,} Hz")
        if time.monotonic() >= self._frames_msg_until:
            self.frameslabel.setText(f"Frames: {self.frame_no:,}")
        if self.mode.currentText() == "Serial (PSoC)":
            self.status.setText("Receiving spectrum data")
        # Top peaks: average of peak_average_frames() frames, refreshed once per block.
        self.peak_accum += self.mags
        self.peak_count += 1
        if self.peak_count >= self.peak_average_frames():
            self.peak_mags = self.peak_accum / self.peak_count
            self.peak_accum = np.zeros(NBINS)
            self.peak_count = 0
            self.update_peak_summary()
        # Graph: redrawn once per plot_update_frames() frames, i.e. for 1 of every N
        # frames that reach the PC ("Frames to display").
        frames_per_redraw = self.plot_update_frames()
        self._plot_acc += 1.0
        if self._plot_acc >= frames_per_redraw - 1e-9:
            self._plot_acc -= frames_per_redraw
            if self._plot_acc >= frames_per_redraw:      # the setting changed a lot
                self._plot_acc = 0.0
            now = time.perf_counter()
            if (self.mode.currentText() == "Simulation"
                    or now - self._last_plot_time >= 0.5 / MAX_PLOT_FPS):
                self._last_plot_time = now
                self.update_plot()
    @staticmethod
    def cusp_smooth(x, y, points_per_bin=16, sharpness=0.65):
        """
        Display-only cusp interpolation around prominent local maxima.
        Every original FFT-bin value is retained exactly. A sharpness
        exponent below 1 creates a pointed peak; 1 gives straight sides.
        """
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        if len(x) < 3:
            return x, y
        smooth_x = np.linspace(
            x[0], x[-1],
            (len(x) - 1) * points_per_bin + 1
        )
        smooth_y = np.interp(smooth_x, x, y)
        # Detect prominent local maxima. The threshold is relative to the
        # displayed scale, so it works for both ADC counts and dBFS.
        if np.max(y) <= 0 and np.min(y) < 0:  # dBFS display
            threshold = np.max(y) - 35.0
        else:  # Linear ADC-count display
            threshold = float(np.max(y)) * 0.12
        peaks = [
            k for k in range(1, len(y) - 1)
            if y[k] >= y[k - 1]
            and y[k] > y[k + 1]
            and y[k] >= threshold
        ]
        # Keep the exponent in its intended mathematical range.
        sharpness = float(np.clip(sharpness, 0.00, 0.95))
        for k in peaks:
            xl, xp, xr = x[k - 1], x[k], x[k + 1]
            yl, yp, yr = y[k - 1], y[k], y[k + 1]
            left_mask = (smooth_x >= xl) & (smooth_x <= xp)
            t_left = (xp - smooth_x[left_mask]) / (xp - xl)
            smooth_y[left_mask] = (
                yp - (yp - yl) * np.power(t_left, 1.0 - sharpness)
            )
            right_mask = (smooth_x >= xp) & (smooth_x <= xr)
            t_right = (smooth_x[right_mask] - xp) / (xr - xp)
            smooth_y[right_mask] = (
                yp - (yp - yr) * np.power(t_right, 1.0 - sharpness)
            )
        # Explicitly restore every original FFT-bin sample so the displayed
        # trace passes through the exact measured bin amplitudes.
        smooth_y[::points_per_bin] = y
        return smooth_x, smooth_y
    def stem_thickness(self):
        return int(self.stem_thick.current())
    def divisions(self):
        return int(self.div_spin.current())
    def show_style_options(self):
        """Each plot style shows only its own option beside Reset Zoom."""
        style = self.plot_style.currentData()
        self.opt_sharp.setVisible(style == "Line")
        self.opt_thick.setVisible(style == "Stem")
        self.opt_div.setVisible(style == "Histogram")
    def on_plot_style_changed(self):
        self.show_style_options()
        self.update_plot()
    def on_plot_mouse_moved(self, pos):
        """Keep one value label visible while hovering over a bar/stem region."""
        if not hasattr(self, "value_labels") or not self.value_labels:
            return
        style = self.plot_style.currentData()
        hovered_bin = None
        if style in ("Histogram", "Stem") and self.plot.sceneBoundingRect().contains(pos):
            if hasattr(self, "current_freq") and hasattr(self, "current_plot_y"):
                point = self.plot.plotItem.vb.mapSceneToView(pos)
                mouse_x, mouse_y = point.x(), point.y()
                bin_width = self.fs / N
                if bin_width > 0:
                    k = int(round(mouse_x / bin_width))
                    if 0 <= k < NBINS:
                        # Same 70%-of-bin hit width for bars and stems.
                        # This deliberately makes each stem's hover area bar-like.
                        x_inside = abs(mouse_x - self.current_freq[k]) <= 0.35 * bin_width
                        top = float(self.current_plot_y[k])
                        baseline = float(self.current_baseline)
                        # Use the visible plot range to give zero/near-zero
                        # bins a small hover target above the baseline.
                        view_range = self.plot.plotItem.vb.viewRange()[1]
                        y_span = abs(float(view_range[1]) - float(view_range[0]))
                        min_hit_height = max(y_span * 0.025, 1e-9)
                        bar_height = max(top - baseline, 0.0)
                        hit_height = max(bar_height, min_hit_height)
                        tolerance = max(hit_height * 0.015, 1e-9)
                        y_inside = (
                            baseline - tolerance
                            <= mouse_y
                            <= baseline + hit_height + tolerance
                        )
                        if x_inside and y_inside:
                            hovered_bin = k
        # Remember the last hovered bin. A stationary mouse produces no new
        # sigMouseMoved events, so plot refreshes must preserve this selection.
        self.hovered_bin = hovered_bin
        self.update_hover_label_visibility()
        self.update_hover_readout()
    def update_hover_label_visibility(self):
        """Keep the selected value visible across periodic plot redraws."""
        style = self.plot_style.currentData()
        selected = getattr(self, "hovered_bin", None)
        if style not in ("Histogram", "Stem"):
            selected = None
        for i, label in enumerate(self.value_labels):
            visible = (i == selected)
            if label.isVisible() != visible:
                label.setVisible(visible)
    def reposition_value_labels(self, *_):
        """Hover labels sit a fixed 9 pixels above the top of the bar (above the top
        face of a 3D bar, above the dot of a stem), whatever the data or the zoom."""
        if not getattr(self, "value_labels", None) or not hasattr(self, "current_plot_y"):
            return
        try:
            pxw, pxh = (float(v) for v in self.plot.plotItem.vb.viewPixelSize())
        except Exception:
            return
        if not (pxw > 0.0 and pxh > 0.0):
            return
        style = self.plot_style.currentData()
        hist = (style == "Histogram")
        hist3d = hist and bool(THEME_STYLE[self.theme_key]["reflect"])
        base = float(self.current_baseline)
        dx = dy = 0.0
        if hist3d:
            dx, dy, _a, _b = depth_offsets(self.fs / N * 0.62, pxw, pxh)
        min_h = 3.0 * pxh if hist else 0.0
        gap = 9.0 * pxh
        if style == "Stem":
            gap += (5 + self.stem_thickness()) / 2.0 * pxh
        for k, label in enumerate(self.value_labels):
            top = max(float(self.current_plot_y[k]), base + min_h)
            label.setPos(float(self.current_freq[k]) + dx / 2.0, top + dy + gap)
    def update_zoom_text_sizes(self, *_):
        self.reposition_value_labels()
        """Scale graph annotations and hover text with the horizontal zoom level."""

        # Current visible frequency range
        x_range = self.plot.plotItem.vb.viewRange()[0]
        visible_span = abs(x_range[1] - x_range[0])

        if visible_span <= 0 or self.fs <= 0:
            return

        # Reference range: full spectrum (0 to Nyquist)
        reference_span = self.fs / 2.0

        # Zoom factor: >1 means zoomed in, <1 means zoomed out
        zoom_factor = reference_span / visible_span

        # Increase/decrease font size logarithmically with zoom
        size_change = 2.0 * np.log2(max(zoom_factor, 0.01))

        # Calculate sizes with independent minimum and maximum limits
        bin_size = int(np.clip(round(7 + size_change), 5, 15))
        lpf_size = int(np.clip(round(9 + size_change), 5, 15))

        # Update FFT bin value labels
        for label in self.value_labels:
            font = label.textItem.font()
            if font.pointSize() != bin_size:
                font.setPointSize(bin_size)
                label.setFont(font)

        # Update LPF -3 dB annotation
        font = self.lpf_label.textItem.font()
        if font.pointSize() != lpf_size:
            font.setPointSize(lpf_size)
            self.lpf_label.setFont(font)

    def adc_mid_counts(self):
        """ADC_MID_COUNT: half of the ADC code span (2048 for 12 bits)."""
        cfg = self.adc_config
        if cfg is None:
            return 2048.0
        return max((cfg.code_max - cfg.code_min + 1) / 2.0, 1.0)
    @staticmethod
    def volts_to_display(v, scale_index, vpc, fs_peak_v):
        """Peak volts -> the unit of the selected scale."""
        v = np.asarray(v, dtype=float)
        if scale_index == 0:
            return v
        if scale_index == 1:
            return v / np.sqrt(2.0)
        if scale_index == 2:
            return v / vpc
        return 20.0 * np.log10(np.maximum(v / max(fs_peak_v, 1e-12), 1e-6))
    @staticmethod
    def cyber_groups(freq, y, base):
        """One 3D pillar per bin, each in its own colour of the 128-colour palette."""
        cols = cyber_bin_colors()
        groups = []
        for k in range(len(freq)):
            if y[k] > base + 1e-12:
                groups.append((cols[k], np.array([freq[k]]),
                               np.array([base]), np.array([y[k]])))
        return groups
    def heat_groups(self, freq, y, scale_index, vpc, fs_peak_v, half_span_v, brick, gap_frac):
        """Bricks of `brick` volts (of the displayed unit) each, whatever the zoom,
        scale or ADC configuration. A brick's colour depends on its level only: light
        blue at 0 to deep red (quickly: within 50 % of ADC_MID_COUNT, then slowly).
        Returns [(rgb, x, lo, hi, is_top), ...], one group per level. is_top marks the
        highest brick that is really drawn in its bar (it gets the coloured top face;
        the others show black there)."""
        vk = np.asarray(self.mags, dtype=float) * vpc       # peak volts per bin
        step = brick * (np.sqrt(2.0) if scale_index == 1 else 1.0)    # in peak volts
        nmax = int(min(np.ceil(float(vk.max()) / step), 600)) if vk.size else 0
        yarr = np.asarray(y, dtype=float)
        farr = np.asarray(freq, dtype=float)
        top_n = np.full(len(vk), -1, dtype=int)     # highest drawn level of each bar
        levels = []
        for n in range(nmax):
            mask = vk > n * step
            if not mask.any():
                break
            yn = float(self.volts_to_display(n * step, scale_index, vpc, fs_peak_v))
            yn1 = float(self.volts_to_display((n + 1) * step, scale_index, vpc, fs_peak_v))
            lo_val = yn + (gap_frac * (yn1 - yn) if n > 0 else 0.0)   # black gap
            idx = np.nonzero(mask)[0]
            hi = np.minimum(yn1, yarr[idx])
            ok = hi > lo_val + 1e-12
            if not ok.any():
                continue
            idx, hi = idx[ok], hi[ok]
            top_n[idx] = n
            levels.append((n, idx, hi, lo_val))
        groups = []
        for n, idx, hi, lo_val in levels:
            t = ((n + 0.5) * step) / max(half_span_v, 1e-12)
            groups.append((heat_color(t), farr[idx], np.full(hi.shape, lo_val), hi,
                           top_n[idx] == n))
        return groups
    @staticmethod
    def backing_from(groups):
        """Black column behind the bricks (so the gaps are black): up to the top of the
        highest drawn brick of every bar."""
        xs, his = [], []
        for g in groups:
            if len(g) > 4:
                m = np.asarray(g[4], dtype=bool)
                xs.append(g[1][m])
                his.append(g[3][m])
        if not xs:
            return None
        return (np.concatenate(xs), np.concatenate(his))
    def brick_groups_per_bar(self, freq, y, base, scale_index, vpc, fs_peak_v, brick,
                             colours, gap_frac):
        """Every bar split into bricks of `brick` volts, one colour per bar."""
        vk = np.asarray(self.mags, dtype=float) * vpc
        step = brick * (np.sqrt(2.0) if scale_index == 1 else 1.0)
        groups = []
        for k in range(len(freq)):
            if vk[k] <= 0.0 or y[k] <= base:
                continue
            nb = int(min(np.ceil(vk[k] / step), 600))
            n = np.arange(nb, dtype=float)
            yn = self.volts_to_display(n * step, scale_index, vpc, fs_peak_v)
            yn1 = self.volts_to_display((n + 1) * step, scale_index, vpc, fs_peak_v)
            lo = yn + np.where(n > 0, gap_frac * (yn1 - yn), 0.0)
            hi = np.minimum(yn1, y[k])
            ok = hi > lo + 1e-12
            if not ok.any():
                continue
            lo, hi = lo[ok], hi[ok]
            tops = np.zeros(len(lo), dtype=bool)
            tops[-1] = True
            groups.append((colours[k], np.full(len(lo), float(freq[k])), lo, hi, tops))
        return groups
    @staticmethod
    def solid_group(freq, yy, base, brushes):
        """All bars as ONE group of solid 3D blocks painted with gradient brushes
        (fast: a handful of fills instead of hundreds of bricks)."""
        mask = np.asarray(yy, dtype=float) > base + 1e-12
        if not mask.any():
            return []
        x = np.asarray(freq, dtype=float)[mask]
        return [(brushes, x, np.full(len(x), base), np.asarray(yy, dtype=float)[mask])]
    def apply_theme(self):
        info = THEME_STYLE[self.theme_key]
        self.plot.setBackground(info["bg"])
        c = QtGui.QColor(info["lpf"])
        self.lpf_fill.setBrush(pg.mkBrush(c.red(), c.green(), c.blue(), 60))
        self.lpf_curve.setPen(pg.mkPen(info["lpf"], width=2.5))
        self.lpf_vline.setPen(pg.mkPen(info["lpf"], width=1.2, style=QtCore.Qt.DotLine))
        self.lpf_marker.setBrush(pg.mkBrush(info["lpf"]))
        reflect = bool(info["reflect"])
        # The glass-floor themes draw their own grid, which stops at the floor.
        self.plot.showGrid(x=not reflect, y=not reflect, alpha=0.25)
        self.style_theme_combo()
    def style_theme_combo(self):
        """The theme dropdown itself shows the theme: yellow box, cyan-to-magenta
        gradient (left to right) or the heat gradient (bottom to top)."""
        key = self.theme_key
        def rgb(c):
            return f"rgb({int(c[0])},{int(c[1])},{int(c[2])})"
        if key == THEME_CYBER:
            stops = ", ".join(f"stop:{pos:.2f} {rgb(tint_rgb(c, 0.12))}" for pos, c in CYBER_STOPS)
            bg = f"qlineargradient(x1:0, y1:0, x2:1, y2:0, {stops})"
        elif key == THEME_HEAT:
            warm = ((0.00, (255, 228, 50)), (0.50, (250, 135, 35)), (1.00, (235, 30, 25)))
            stops = ", ".join(f"stop:{p:.2f} {rgb(tint_rgb(c, 0.06))}" for p, c in warm)
            bg = f"qlineargradient(x1:0, y1:1, x2:0, y2:0, {stops})"      # yellow below, red above
        else:
            bg = "#FFE04A"
        self.theme_combo.setStyleSheet(
            "QComboBox { color: #000000; font-weight: bold; background: %s; }" % bg)
        self.theme_combo.setProperty("arrowDark", True)
        self.theme_combo.update()
    def on_theme_changed(self, *_):
        self.theme_key = self.theme_combo.currentData() or THEME_MONO
        self.sync_display_option()          # each theme keeps its own "Frames to display"
        self.apply_theme()
        self.update_plot()
        self.reset_zoom()      # the reflecting themes need room below the zero line
    def render_spectrum(self, style, freq, y, base, scale_index, vpc):
        """Draw the spectrum with the active theme and plot style."""
        key = self.theme_key
        info = THEME_STYLE[key]
        mono = (key == THEME_MONO)
        reflect = bool(info["reflect"])
        hist = (style == "Histogram")
        bin_w = self.fs / N
        nyq = self.fs / 2.0
        cfg = self.adc_config
        fs_peak_v = ((cfg.v_max_uv - cfg.v_min_uv) / 1e6 / 2.0) if cfg else 1.024
        vpc_safe = vpc if vpc else 1.0
        mid = self.adc_mid_counts()
        half_span_v = mid * vpc_safe          # volts at ADC_MID_COUNT
        thickness = self.stem_thickness()
        div = self.divisions()
        bar_w3d = bin_w * 0.62
        yy = np.asarray(y, dtype=float)
        # Plot position of an amplitude of t * ADC_MID_COUNT in the current scale.
        def y_of_t(t):
            return float(self.volts_to_display(t * half_span_v, scale_index, vpc_safe, fs_peak_v))
        def y_of_t_mirror(t):
            return base - REFLECT_SCALE * (y_of_t(t) - base)
        solid_mono = hist and mono and div == 0
        self.curve.setVisible(style == "Line")
        self.curve_refl.setVisible(style == "Line" and reflect)
        self.stem_lines.setVisible(style == "Stem" and mono)
        self.stem_markers.setVisible(style == "Stem")
        self.stem_art.setVisible(style == "Stem" and not mono)
        self.stem_art_refl.setVisible(style == "Stem" and reflect)
        self.bar_graph.setVisible(solid_mono)
        self.bars_art.setVisible(hist and not solid_mono)
        self.bars_refl.setVisible(hist and reflect)
        # Glass floor + grid (the grid stops at the floor). Only 3D histograms have
        # depth, so only there the floor starts a little above the zero line.
        self.floor_item.set_state(base, bar_w3d, hist and reflect, info["bg"], reflect)
        self.grid_item.set_state(reflect, base, bar_w3d, hist and reflect)
        if style == "Line":
            smooth_freq, smooth_y = self.cusp_smooth(
                freq, y, points_per_bin=16, sharpness=self.sharpness.value())
            if scale_index in (0, 1, 2):
                smooth_y = np.maximum(smooth_y, 0)
            if mono:
                self.curve.setData(smooth_freq, smooth_y,
                                   pen=pg.mkPen(self.SPECTRUM_COLOR, width=2),
                                   fillLevel=None)
                return
            if key == THEME_CYBER:
                pen = gradient_pen(cyber_gradient(0.0, nyq, 255), 2.6)
                brush = QtGui.QBrush(cyber_gradient(0.0, nyq, 150))
                pen_r = gradient_pen(cyber_gradient(0.0, nyq, 175), 2.0)
                brush_r = QtGui.QBrush(cyber_gradient(0.0, nyq, 100))
            else:
                pen = gradient_pen(heat_gradient(y_of_t, 255), 2.6)
                brush = QtGui.QBrush(heat_gradient(y_of_t, 150))
                pen_r = gradient_pen(heat_gradient(y_of_t_mirror, 175), 2.0)
                brush_r = QtGui.QBrush(heat_gradient(y_of_t_mirror, 100))
            self.curve.setData(smooth_freq, smooth_y, pen=pen,
                               fillLevel=base, fillBrush=brush)
            self.curve_refl.setData(smooth_freq, base - REFLECT_SCALE * (smooth_y - base),
                                    pen=pen_r, fillLevel=base, fillBrush=brush_r)
        elif style == "Stem":
            marker = 5 + thickness
            if mono:
                stem_x = np.empty(NBINS * 3)
                stem_y = np.empty(NBINS * 3)
                stem_x[0::3] = freq
                stem_x[1::3] = freq
                stem_x[2::3] = np.nan
                stem_y[0::3] = base
                stem_y[1::3] = y
                stem_y[2::3] = np.nan
                self.stem_lines.setPen(pg.mkPen(self.SPECTRUM_COLOR, width=thickness))
                self.stem_lines.setData(stem_x, stem_y)
                self.stem_markers.setData(
                    x=freq, y=y, size=marker,
                    brush=pg.mkBrush(self.SPECTRUM_COLOR),
                    pen=pg.mkPen(self.SPECTRUM_COLOR))
                return
            if key == THEME_CYBER:
                pen = gradient_pen(cyber_gradient(0.0, nyq, 255), thickness)
                pen_r = gradient_pen(cyber_gradient(0.0, nyq, 160), thickness)
                colours = cyber_bin_colors()
            else:
                pen = gradient_pen(heat_gradient(y_of_t, 255), thickness)
                pen_r = gradient_pen(heat_gradient(y_of_t_mirror, 160), thickness)
                colours = heat_color(np.asarray(self.mags, dtype=float) / mid)
            floor = np.full(NBINS, base)
            self.stem_art.set_lines(freq, floor, y, pen)
            self.stem_art_refl.set_lines(freq, floor, base - REFLECT_SCALE * (yy - base), pen_r)
            brushes = [pg.mkBrush(int(c[0]), int(c[1]), int(c[2])) for c in colours]
            self.stem_markers.setData(x=freq, y=y, size=marker, brush=brushes,
                                      pen=pg.mkPen(255, 255, 255, 90, width=1))
        else:
            # Like the flat yellow histogram, every bin stays visible as a small block
            # even when its value is 0 (about 3 pixels high).
            try:
                min_h = 3.0 * float(self.plot.plotItem.vb.viewPixelSize()[1])
            except Exception:
                min_h = 0.0
            stub = yy < base + min_h
            if mono:
                if div == 0:
                    self.bar_graph.setOpts(x=freq, height=np.maximum(yy - base, min_h),
                                           y0=base, width=bin_w * 0.7)
                    return
                yellow = (255, 224, 74)
                groups = self.brick_groups_per_bar(
                    freq, yy, base, scale_index, vpc_safe, fs_peak_v, 0.1 / div,
                    [yellow] * NBINS, BRICK_GAP_FRAC)
                if min_h > 0.0 and stub.any():
                    xs = np.asarray(freq, dtype=float)[stub]
                    groups = groups + [(yellow, xs, np.full(len(xs), base),
                                        np.full(len(xs), base + min_h))]
                self.bars_art.set_blocks(groups, bin_w * 0.7, base, None, flat=True)
                return
            nq = nyq
            def cyber_set():
                return BrushSet(
                    QtGui.QBrush(cyber_gradient(0.0, nq, 255)),
                    QtGui.QBrush(cyber_gradient(0.0, nq, 255, 0.55)),
                    QtGui.QBrush(cyber_gradient(0.0, nq, 255, 1.0, 0.30)),
                    QtGui.QBrush(cyber_gradient(0.0, nq, 70)),
                    QtGui.QBrush(cyber_gradient(0.0, nq, 52, 0.55)))
            yvis = np.maximum(yy, base + min_h)       # at least a few pixels tall
            backing = None
            if key == THEME_CYBER:
                if div == 0:
                    groups = self.solid_group(freq, yvis, base, cyber_set())
                else:
                    groups = self.brick_groups_per_bar(
                        freq, yy, base, scale_index, vpc_safe, fs_peak_v, 0.1 / div,
                        cyber_bin_colors(), BRICK_GAP_FRAC)
                    backing = self.backing_from(groups)
                    if min_h > 0.0 and stub.any():
                        groups = groups + self.solid_group(
                            np.asarray(freq, dtype=float)[stub],
                            np.full(int(stub.sum()), base + min_h), base, cyber_set())
            else:
                if div == 0:
                    groups = self.solid_group(freq, yvis, base, BrushSet(
                        QtGui.QBrush(heat_gradient(y_of_t, 255)),
                        QtGui.QBrush(heat_gradient(y_of_t, 255, 0.55)),
                        QtGui.QBrush(heat_gradient(y_of_t, 255, 1.0, 0.30)),
                        QtGui.QBrush(heat_gradient(y_of_t_mirror, 70)),
                        QtGui.QBrush(heat_gradient(y_of_t_mirror, 52, 0.55))))
                else:
                    groups = self.heat_groups(freq, y, scale_index, vpc_safe, fs_peak_v,
                                              half_span_v, 0.1 / div, BRICK_GAP_FRAC)
                    backing = self.backing_from(groups)
                    if min_h > 0.0 and stub.any():
                        xs = np.asarray(freq, dtype=float)[stub]
                        groups = groups + [(heat_color(0.0), xs, np.full(len(xs), base),
                                            np.full(len(xs), base + min_h),
                                            np.ones(len(xs), dtype=bool))]
            self.bars_art.set_blocks(groups, bar_w3d, base, backing)
            self.bars_refl.set_blocks(groups, bar_w3d, base)
    def update_plot(self):
        if self.fs <= 0:
            return
        freq = np.arange(NBINS) * (self.fs / N)
        cfg = self.adc_config
        v_per_code = cfg.volts_per_code if cfg else None
        # Convert FFT magnitudes (ADC-code peak amplitude) to selected display units.
        volts_peak = self.mags * v_per_code if v_per_code is not None else None
        scale_index = self.scale.currentIndex()
        scale_changed = (self._last_scale_index != scale_index)
        fs_changed = (self._last_plot_fs != self.fs)
        if scale_index == 0:  # V peak
            if volts_peak is None:
                y = np.zeros_like(self.mags)
                self.plot.setLabel("left", "Amplitude", units="V peak (ADC config unavailable)")
            else:
                y = volts_peak
                self.plot.setLabel("left", "Amplitude", units="V peak")
            if scale_changed: self.apply_y_range(max(0.01, float(np.max(y)) * 1.15), 0.0)
        elif scale_index == 1:  # V RMS for sinusoidal components
            if volts_peak is None:
                y = np.zeros_like(self.mags)
                self.plot.setLabel("left", "Amplitude", units="V RMS (ADC config unavailable)")
            else:
                y = volts_peak / np.sqrt(2.0)
                self.plot.setLabel("left", "Amplitude", units="V RMS")
            if scale_changed: self.apply_y_range(max(0.01, float(np.max(y)) * 1.15), 0.0)
        elif scale_index == 2:  # raw counts for debugging
            y = self.mags
            self.plot.setLabel("left", "Peak amplitude", units="ADC-code counts")
            if scale_changed: self.apply_y_range(max(100, float(np.max(y)) * 1.15), 0.0)
        else:  # dBFS relative to ADC full-scale peak
            if cfg and v_per_code:
                full_scale_peak_v = (cfg.v_max_uv - cfg.v_min_uv) / 1e6 / 2.0
                denom = max(full_scale_peak_v, 1e-12)
                y = 20 * np.log10(np.maximum(volts_peak / denom, 1e-6))
            else:
                y = np.full_like(self.mags, -120.0)
            self.plot.setLabel("left", "Amplitude", units="dBFS")
            if scale_changed: self.apply_y_range(5, -120)
        self.current_freq = freq.copy()
        self.current_plot_y = np.asarray(y, dtype=float).copy()
        self.current_baseline = -120.0 if scale_index == 3 else 0.0
        style = self.plot_style.currentData()
        show_bin_values = style in ("Stem", "Histogram")
        for label in self.value_labels:
            label.setVisible(False)
        self.render_spectrum(style, freq, y, self.current_baseline, scale_index, v_per_code)
        # Prepare the label text/position for each bin, but hide it by default.
        # The hover handler reveals only the label for the bar under the cursor.
        for k, label in enumerate(self.value_labels):
            if scale_index == 3:  # dBFS
                value_text = f"{y[k]:.2f}"
            elif scale_index == 2:  # ADC counts
                value_text = f"{y[k]:.0f}"
            else:  # Volts peak and Volts RMS
                value_text = f"{y[k]:.3f}"
            label.setText(value_text)
            label.setVisible(False)
        self.reposition_value_labels()
        # Do not lose the hover selection when the plot refreshes periodically.
        self.update_hover_label_visibility()
        if fs_changed:
            x0, x1 = self.x_view_range()
            self.plot.setXRange(x0, x1, padding=0)
        self._last_plot_fs = self.fs
        self._last_scale_index = scale_index
        if scale_changed:
            self._fit_lpf_y = True
        self.update_lpf_curve(scale_index)
        self.update_hover_readout()
    def format_bin_value(self, bin_index, scale_index, mags=None):
        """Format one FFT-bin amplitude in the independently selected scale.
        `mags` selects the spectrum to read (default: the live frame)."""
        magnitude = float((self.mags if mags is None else mags)[bin_index])
        cfg = self.adc_config
        v_per_code = cfg.volts_per_code if cfg else None
        if scale_index == 2:
            return f"{magnitude:.0f} counts"
        if v_per_code is None:
            return "ADC config unavailable"
        volts_peak = magnitude * v_per_code
        if scale_index == 0:
            return f"{volts_peak:.3f} Vpk"
        if scale_index == 1:
            return f"{(volts_peak / np.sqrt(2.0)):.3f} Vrms"
        full_scale_peak_v = (cfg.v_max_uv - cfg.v_min_uv) / 1e6 / 2.0
        dbfs = 20.0 * np.log10(max(volts_peak / max(full_scale_peak_v, 1e-12), 1e-6))
        return f"{dbfs:.2f} dBFS"
    def update_hover_readout(self, **_):
        """Update the toolbar readout for the currently hovered FFT bin."""
        k = self.hovered_bin
        if k is None or not (0 <= k < NBINS):
            self.hover_readout.setText("")
            return
        frequency = self.current_freq[k]
        value = self.format_bin_value(k, self.hover_scale.currentIndex())
        self.hover_readout.setText(f"{frequency:.2f} Hz | {value}")
    def on_acc_signal_changed(self, *_args):
        """Allowed harmonics follow the signal: DC and Sin have none besides themselves,
        Tri and Sqr offer the first four odd harmonics (f, 3f, 5f, 7f)."""
        self.amp_default_for_measurement()
        sig = self.acc_signal.currentText()
        self.acc_harm.blockSignals(True)
        self.acc_harm.clear()
        if sig in ("Tri", "Sqr"):
            for order in ACC_HARMONIC_ORDERS:
                self.acc_harm.addItem(f"{ordinal(order)} ({'f' if order == 1 else str(order) + 'f'})", order)
        elif sig == "Sin":
            self.acc_harm.addItem("1st (f)", 1)
        else:
            self.acc_harm.addItem("DC (bin 0)", 1)
        self.acc_harm.setCurrentIndex(0)
        self.acc_harm.blockSignals(False)
        self.acc_harm.setEnabled(sig in ("Tri", "Sqr"))
        self.acc_freq.setEnabled(sig != "DC")
        self.acc_offset.setEnabled(sig != "DC")
        self.acc_amp_text.setText("DC" if sig == "DC" else "Amp")
        self.update_accuracy(force=True)
    def on_acc_what_changed(self, *_args):
        """Frequency mode needs only the input frequency (as the reference); Amplitude
        mode needs the signal description and offers raw-bin / interpolated."""
        self.amp_default_for_measurement()
        amp = self.acc_what.currentText() == "Amplitude"
        # Amplitude: all inputs and the three results, no text on the right.
        # Frequency: no input from the user, only the measured frequency and the note.
        amp_panels = (self.acc_mode, self.p_sig, self.p_frq, self.p_amp, self.p_off,
                      self.p_har, self.p_exp)
        # Amplitude: Error sits next to Expected / Measured. Frequency: Error goes to the
        # far right, after the info text.
        line = self._acc_line
        spacer = line.itemAt(self._fm_spacer_index).spacerItem()
        # Order matters: Qt resizes the window as soon as a widget is shown, so the
        # panels that are going away are hidden BEFORE the new ones are shown. Otherwise
        # both sets are visible for a moment, the window is forced wider than the screen
        # and stays that way.
        if amp:
            self.p_ffrq.setVisible(False)
            spacer.changeSize(0, 0, QtWidgets.QSizePolicy.Fixed,
                              QtWidgets.QSizePolicy.Minimum)
            line.removeWidget(self.p_err)
            line.insertWidget(line.indexOf(self.acc_info), self.p_err)
            self.acc_info.setVisible(False)
            for w in amp_panels:
                w.setVisible(True)
        else:
            for w in amp_panels:
                w.setVisible(False)
            self.acc_info.setVisible(True)
            line.removeWidget(self.p_err)
            line.addWidget(self.p_err)
            spacer.changeSize(160, 0, QtWidgets.QSizePolicy.Fixed,
                              QtWidgets.QSizePolicy.Minimum)
            self.p_ffrq.setVisible(True)
        self.p_err.setVisible(True)
        line.invalidate()
        self.acc_freq_text.setText("Freq")
        self.acc_expected_text.setText("Expected")
        self.acc_estimated_text.setText("Measured" if amp else "Frequency")
        self.update_accuracy(force=True)
    def on_acc_enabled(self, on):
        self.amp_default_for_measurement()
        self.update_accuracy(force=True)
    @staticmethod
    def fmt_volts(v):
        return f"{v * 1000.0:.2f} mV" if abs(v) < 0.1 else f"{v:.4f} V"
    def acc_clear(self, info=""):
        for lab in (self.acc_expected, self.acc_estimated, self.acc_error):
            lab.setText("")
        self.acc_error.setStyleSheet("font-weight: bold; color: #E6F4FF;")
        self.acc_info.setText(info)
    def acc_set_error(self, err, text, limits=(5.0, 10.0)):
        if err is None:
            self.acc_error.setText("—")
            colour = "#E6F4FF"
        else:
            self.acc_error.setText(text)
            colour = ("#35D49A" if abs(err) < limits[0]
                      else ("#FFB454" if abs(err) < limits[1] else "#FF647C"))
        self.acc_error.setStyleSheet(f"font-weight: bold; color: {colour};")
    def acc_fm_update_limit(self):
        """The frequency input may go from 0 to Fs/2."""
        mx = max(0.1, float(self.fs) / 2.0)
        if abs(self.acc_fm_freq.maximum() - mx) > 1e-9:
            self.acc_fm_freq.blockSignals(True)
            self.acc_fm_freq.setMaximum(mx)
            self.acc_fm_freq.blockSignals(False)
    def update_accuracy(self, *_args, force=False):
        """Accuracy measurement on the RECEIVED spectrum (the average used by "Top
        peaks", amplitude correction included). Refreshed together with the Top peaks
        display, and at once when an input changes. Unchecked / Simulation: no output."""
        if not hasattr(self, "acc_box"):
            return
        self.acc_fm_update_limit()
        if self.mode.currentText() == "Simulation" or not self.acc_box.isChecked():
            self.acc_clear()
            return
        cfg = self.adc_config
        vpc = None if cfg is None else cfg.volts_per_code
        if (cfg is None or vpc is None or self.last_serial_frame_time is None
                or float(np.max(self.peak_mags)) <= 0.0):
            self.acc_clear("Waiting for spectrum data")
            return
        volts = np.asarray(self.peak_mags, dtype=float) * vpc
        fs = float(self.fs)
        win = self.applied_window_id
        if self.acc_what.currentText() == "Frequency":
            self.acc_show_frequency(volts, fs, win)
        else:
            self.acc_show_amplitude(volts, fs, win, cfg, force)
    def acc_show_frequency(self, volts, fs, win):
        """Fundamental = the strongest detected tone (DC excluded); its position
        between two bins comes from the window's shape (acc_measure_frequency)."""
        peaks = [k for k in self.detect_peaks(self.peak_mags) if k != 0]
        if not peaks:
            self.acc_clear("No tone found in the spectrum")
            return
        kp = peaks[0]
        f_est, fit = acc_measure_frequency(volts, kp, fs, win, self.dc_mode)
        pos = fit["pos"]
        bin_hz = fs / N
        # Measured frequency, and its error against the frequency entered by the user.
        self.acc_expected.setText("")
        self.acc_estimated.setText(f"{f_est:,.1f} Hz")
        f_in = float(self.acc_fm_freq.value())
        err = (f_est - f_in) / f_in * 100.0 if f_in > 0.0 else None
        self.acc_set_error(err, "—" if err is None else f"{err:+.2f} %")
        parts = [f"bin {pos:.2f} (fit of bins {', '.join(str(k) for k in fit['bins'])})"
                 if fit["ok"] else f"bin {kp} (not interpolated)",
                 f"{bin_hz:,.1f} Hz/bin",
                 f"{self.window_name(win)} window"]
        if fit["dc_hit"]:
            parts.append("tone inside the DC leakage of this window: use DC mode 3 / 4")
        note = acc_edge_note(pos, win)
        if note:
            parts.append(note)
        self.acc_info.setText("  |  ".join(parts))
    def acc_show_amplitude(self, volts, fs, win, cfg, force):
        """Raw bin: measured = strongest received bin at the harmonic; expected = what
        that bin should show (window scalloping at that offset, DC mode, LPF).
        Interpolated: measured = bins around the harmonic combined with the window
        shape (acc_interpolate); expected = the true harmonic amplitude (x LPF gain)."""
        signal = self.acc_signal.currentText()
        order = int(self.acc_harm.currentData() or 1)
        raw = self.acc_mode.currentText() == "Raw bin"
        lpf = None if self.applied_lpf_hz <= 0 else (int(self.applied_lpf_hz),
                                                     int(self.applied_lpf_slope))
        key = (signal, self.acc_freq.value(), self.acc_amp.value(), self.acc_offset.value(),
               order, int(fs), win, self.dc_mode, lpf,
               (cfg.resolution_bits, cfg.coding, cfg.v_min_uv, cfg.v_max_uv, cfg.code_min,
                cfg.code_max, cfg.gain_ppm))
        if force or key != self._acc_key or self._acc_result is None:
            self._acc_key = key
            # Reference model of the ideal chain (no amplitude correction).
            self._acc_result = acc_estimate(
                cfg, fs, signal, self.acc_freq.value(), self.acc_amp.value(),
                self.acc_offset.value(), order, win, self.dc_mode, lpf=lpf, boost=False)
        res = self._acc_result
        if res is None:
            self.acc_clear("Waiting for spectrum data")
            return
        b = res["bin"]
        lpf_g = 1.0
        if lpf is not None and signal != "DC":
            lpf_g = float(lpf_gain(res["f_a"], fs, lpf[0], lpf[1]))
        interpolated = False
        if signal == "DC":
            kp = 0
            measured = float(volts[0])
            expected = float(res["volts"][0])
        elif raw:
            kp = acc_raw_bin(volts, b, signal, win, self.dc_mode)
            measured = float(volts[kp])
            expected = float(res["volts"][kp])
        else:
            kp = acc_raw_bin(volts, b, signal, win, self.dc_mode)
            fit = acc_fit_tone(volts, kp, win, self.dc_mode)
            measured, interpolated = fit["amp"], fit["ok"]
            expected = res["expected"] * lpf_g
        err = (measured - expected) / expected * 100.0 if expected > 0.0 else None
        self.acc_expected.setText(self.fmt_volts(expected))
        self.acc_estimated.setText(self.fmt_volts(measured))
        self.acc_set_error(err, "—" if err is None else f"{err:+.2f} %")
        parts = []
        if signal == "DC":
            parts.append("bin 0 (DC)")
        else:
            where = f"{res['f_h']:,.1f} Hz"
            if res["aliased"]:
                where += f" (aliased to {res['f_a']:,.1f} Hz)"
            where += f" = bin {b:.2f}"
            parts.append(where)
            if raw:
                parts.append(f"raw bin {kp}")
            elif interpolated:
                parts.append(f"window fit of bins {', '.join(str(k) for k in fit['bins'])} "
                             f"(tone at bin {fit['pos']:.2f})")
            else:
                parts.append(f"bin {kp}: not interpolated")
            dc_leak = acc_dc_leak(win)[kp] * float(volts[0])
            if (self.dc_mode in (DC_MODE_RAW, DC_MODE_MIDPOINT)
                    and dc_leak > 0.05 * max(float(volts[kp]), 1e-12)):
                parts.append("inside the DC leakage of this window: use DC mode 3 / 4")
            note = acc_edge_note(b, win)
            if note:
                parts.append(note)
        parts.append(f"{self.window_name(win)} window, DC mode {self.dc_mode}")
        if lpf:
            parts.append(f"LPF {lpf[0]} Hz" + (f" ({20 * np.log10(max(lpf_g, 1e-9)):+.1f} dB)"
                                               if signal != "DC" else ""))
        parts.append(f"{(PEAK_BOOST - 1) * 100:.0f} % correction")
        if res["clipped"]:
            parts.append("signal reaches the ADC limits (clipping)")
        self.acc_info.setText("  |  ".join(parts))
    def refresh_performance(self):
        """PSoC score = Fs x spectrum update rate of the PSoC (refreshed with the
        once-per-second statistics packet). PC score = Fs x PC receive rate."""
        if not hasattr(self, "perf_label") or not hasattr(self, "perf_pc_label"):
            return
        serial = self.mode.currentText() == "Serial (PSoC)"
        rate = self.shown_psoc_rate()
        if serial and rate is not None and rate > 0:
            psoc = f"{float(self.fs) * float(rate) / 1e6:.2f} Million"
        else:
            psoc = "—"
        pc_rate = getattr(self, "pc_rate", None)
        if serial and pc_rate is not None and pc_rate > 0:
            pc = f"{float(self.fs) * float(pc_rate) / 1e6:.2f} Million"
        else:
            pc = "—"
        self.perf_label.setText(f"PSoC: {psoc}")
        self.perf_pc_label.setText(f"PC: {pc}")
    def update_peak_summary(self, **_):
        """Display the top 4 detected peaks using the independent peak scale."""
        if not hasattr(self, "peak_summary"):
            return
        self.update_accuracy()              # same pace as the voltage display
        self.refresh_performance()
        # Measured on the average of the last PEAK_AVERAGE_FRAMES frames.
        peak_indices = self.detect_peaks(self.peak_mags)[:4]
        if not peak_indices:
            self.peak_summary.setText("—")
            return
        scale_index = self.peak_scale.currentIndex()
        entries = [
            f"{self.current_freq[k]:.3f} Hz: {self.format_bin_value(k, scale_index, self.peak_mags)}"
            for k in peak_indices
        ]
        self.peak_summary.setText("   |   ".join(entries))
    def detect_peaks(self, m):
        """
        Peak = the strongest bin of each run of adjacent bins that are above
        the threshold (12% of the largest bin, at least 8 counts). Grouping
        adjacent bins stops one wide peak being reported as several.
        DC (bin 0) and Nyquist (last bin) take part like any other bin; having
        only one neighbour, they are judged against that neighbour alone.
        A DC or Nyquist component leaks into its nearest bins with a gain that
        depends on the window, so bins that are fully explained by that
        leakage are not reported as separate peaks.
        """
        m = np.asarray(m, dtype=float)
        n = len(m)
        if n < 3 or np.max(m) <= 0:
            return []
        w = window_coeffs(self.applied_window_id)
        leak = 2.0 * np.abs(np.fft.rfft(w)) / float(np.sum(w))  # gain per bin offset
        mode = self.dc_mode
        suppressed = np.zeros(n, dtype=bool)
        if mode == DC_MODE_RAW:
            # Raw ADC: bin 0 is the absolute DC level and, with a window, that DC
            # leaks into bins 1, 2, ... Those bins are explained by the DC and are
            # left out, also when the threshold is chosen.
            if m[0] >= 8.0:
                for off in range(1, 6):
                    if off < n - 1 and m[off] <= 1.15 * leak[off] * m[0] + 4.0:
                        suppressed[off] = True
                    else:
                        break
            rest = m[1:][~suppressed[1:]]
            ref = float(np.max(rest)) if rest.size else 0.0
        elif mode in (DC_MODE_MEAN, DC_MODE_MEAN_AC):
            # Absolute DC in bin 0: the threshold is relative to the largest AC bin,
            # otherwise a big DC level would hide the weaker tones.
            ref = float(np.max(m[1:]))
        else:
            ref = float(np.max(m))
        threshold = max(8.0, ref * 0.12)
        active = (m >= threshold) & ~suppressed
        # Mean subtraction removes DC before the FFT, so DC does not leak; in raw
        # mode the DC leakage was handled above. Only mode 2 still has to check
        # the DC edge here.
        edges = (((n - 1, -1),) if mode in (DC_MODE_RAW, DC_MODE_MEAN, DC_MODE_MEAN_AC)
                 else ((0, 1), (n - 1, -1)))
        for edge, step in edges:
            if m[edge] < threshold:
                continue
            for off in range(1, 6):
                k = edge + step * off
                if 0 < k < n - 1 and m[k] <= 1.15 * leak[off] * m[edge] + 4.0:
                    active[k] = False
                else:
                    break
        regions = []
        k = 0
        while k < n:
            if not active[k]:
                k += 1
                continue
            first = k
            while k < n and active[k]:
                k += 1
            regions.append(first + int(np.argmax(m[first:k])))
        return sorted(regions, key=lambda idx: m[idx], reverse=True)
    def toggle_serial(self):
        if self.reader:
            self.stop_serial()
            self.connect_btn.setText("Connect")
            self.status.setText("Disconnected from PSoC")
            return
        port=self.port.currentData()
        if not port:
            self.status.setText("No valid COM port selected"); return
        # The DC mode, Fs and TX decimation chosen in the GUI are sent before START.
        self.dc_mode = self.selected_dc_mode()
        self.psoc_rate = None
        dec = int(self.dec_spin.value())
        self.applied_dec = dec
        self.sync_display_option()
        # The ADC resolution chosen in the GUI is sent before START; the highest
        # Fs depends on the resolution, so the Fs box follows it first.
        adc_bits = self.selected_adc()
        self.applied_adc_bits = adc_bits
        self._adc_verify = adc_bits
        self.update_fs_limits(adc_bits)
        fs_hz = int(self.fs_spin.value())
        self.applied_fs_hz = fs_hz
        self._fs_verify = fs_hz
        self._fs_verify_frames = 0
        self._fs_wait_config = False
        self.reader=SerialReader(port,int(self.baud.currentText()),self.applied_window_id,0,
                                 fs_hz, self.dc_mode, dec, adc_bits)
        self.last_serial_frame_time = None
        self.connect_started = time.perf_counter()
        self.serial_open = False
        self._fit_lpf_y = True
        self.reset_session()
        self.adc_config = None
        self.serial_config_received = False
        self.adclabel.setText("ADC: Awaiting configuration")
        self.status.setText("Opening serial port...")
        self.reader.event.connect(self.handle_serial_event)
        self.reader.status.connect(self.status.setText)
        self.reader.error.connect(self.serial_error)
        self.reader.connected.connect(self.update_connection_indicator)
        self.reader.start()
        self.connect_btn.setText("Disconnect")
        self.set_ack(self.fs_ack, f"Applied Fs {fs_hz} Hz", "ok")
        self.show_dc_active()
        self.show_dec_active()
        self.set_window_ack(f"Applied {self.window_name(self.applied_window_id)}", "ok")
        self.update_plot_overlay()
    def update_connection_indicator(self, connected):
        self.serial_open = bool(connected)
        self.refresh_connection_label()
        # The open port cannot be changed on the fly, so lock the port
        # selectors while connected and unlock them after Disconnect.
        self.update_selected_port_controls()
        self.update_plot_overlay()
    def serial_error(self,msg):
        self.status.setText("Serial error: "+msg)
        self.stop_serial()
        self.connect_btn.setText("Connect")
    def stop_serial(self):
        had_reader = self.reader is not None
        if self.reader:
            # Always tell the PSoC to stop (also on window close / errors),
            # otherwise it keeps streaming and the next session misses START.
            try:
                self.reader.command("STOP")
            except Exception:
                pass
            self.reader.stop()
            self.reader=None
        self.serial_open = False
        if had_reader:
            self.dc_mode = self.selected_dc_mode()
            self.psoc_rate = None
            self._fs_verify = None
            self.fs_selection_changed()
            self.show_dc_active()
            self.dec_selection_changed()
            # Forget the last spectrum so stale PSoC data is never left on screen.
            self.mags = np.zeros(NBINS)
            self.last_serial_frame_time = None
            self.ratelabel.setText("Spectrum update rate: —")
            self.reset_pc_rate()
            self.reset_peak_average()
            self.update_plot()
            self.update_peak_summary()
        if hasattr(self, "connection_label"):
            self.update_connection_indicator(False)
            self.update_selected_port_controls()
    def send_command(self, command):
        if self.reader:
            self.reader.command(command)
            self.status.setText("Sent: "+command)
        else:
            self.status.setText("Not connected; command not sent")
    def disable_lpf(self):
        self.lpf_on.setChecked(False)
    def closeEvent(self,event):
        if hasattr(self,"timer"): self.timer.stop()
        self.stop_serial()
        event.accept()
def main():
    # Follow the display scaling of the PC (also fractional, e.g. 125 %), so the
    # layout keeps its proportions on laptops as well.
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_UseHighDpiPixmaps, True)
    if hasattr(QtCore.Qt, "HighDpiScaleFactorRoundingPolicy"):
        QtWidgets.QApplication.setHighDpiScaleFactorRoundingPolicy(
            QtCore.Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyle(ArrowStyle("Fusion"))
    app.setStyleSheet("""
        /* ================= MAIN WINDOW ================= */
        QMainWindow, QWidget {
            background-color: #111821;
            color: #E6EDF7;
            font-family: "Segoe UI";
            font-size: 10pt;
        }
        /* ================= GROUP BOXES ================= */
        QGroupBox {
            background-color: #1A2635;
            border: 1px solid #30445B;
            border-radius: 10px;
            margin-top: 13px;
            padding: 9px 8px 5px 8px;
            font-weight: bold;
            color: #45C5FF;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            left: 12px;
            padding: 0 6px;
            color: #45C5FF;
        }
        /* Check box in a group box title (Accuracy measurement on / off). */
        QGroupBox::indicator {
            width: 14px;
            height: 14px;
            border: 1px solid #45C5FF;
            border-radius: 3px;
            background-color: #0F1620;
        }
        QGroupBox::indicator:checked {
            background-color: #45C5FF;
            image: none;
        }
        /* ================= INPUT FIELDS ================= */
        QComboBox, QSpinBox, QDoubleSpinBox {
            background-color: #253449;
            color: #F0F5FC;
            border: 1px solid #405873;
            border-radius: 6px;
            padding: 2px 8px;
            min-height: 26px;
            selection-background-color: #287DB5;
        }
        QComboBox:hover, QSpinBox:hover, QDoubleSpinBox:hover {
            border: 1px solid #45C5FF;
        }
        QComboBox QAbstractItemView {
            background-color: #253449;
            color: #F0F5FC;
            selection-background-color: #287DB5;
            border: 1px solid #45C5FF;
            outline: none;
        }
        /* ================= DROPDOWN ARROWS ================= */
        QComboBox::drop-down {
            subcontrol-origin: padding;
            subcontrol-position: top right;
            width: 25px;
            background-color: #304D68;
            border-left: 1px solid #456581;
            border-top-right-radius: 5px;
            border-bottom-right-radius: 5px;
        }
        QComboBox::drop-down:hover {
            background-color: #167FA5;
        }
        /* ================= SPIN BOX ARROWS ================= */
        QSpinBox::up-button,
        QDoubleSpinBox::up-button {
            subcontrol-origin: border;
            subcontrol-position: top right;
            width: 23px;
            background-color: #315B7B;
            border-left: 1px solid #456581;
            border-top-right-radius: 5px;
            border-bottom: 1px solid #1C344A;
        }
        QSpinBox::down-button,
        QDoubleSpinBox::down-button {
            subcontrol-origin: border;
            subcontrol-position: bottom right;
            width: 23px;
            background-color: #284966;
            border-left: 1px solid #456581;
            border-bottom-right-radius: 5px;
            border-top: 1px solid #3D617D;
        }
        QSpinBox::up-button:hover,
        QDoubleSpinBox::up-button:hover {
            background-color: #168FAF;
        }
        QSpinBox::down-button:hover,
        QDoubleSpinBox::down-button:hover {
            background-color: #167FA5;
        }
        QSpinBox::up-button:pressed,
        QDoubleSpinBox::up-button:pressed,
        QSpinBox::down-button:pressed,
        QDoubleSpinBox::down-button:pressed {
            background-color: #123B55;
            border: 1px solid #45C5FF;
        }
        QDoubleSpinBox:disabled {
            background-color: #18222E;
            color: #687789;
            border: 1px solid #293746;
        }
        QLabel:disabled {
            color: #687789;
        }
        QDoubleSpinBox::up-button:disabled,
        QDoubleSpinBox::down-button:disabled {
            background-color: #18222E;
            border: 1px solid #293746;
        }
        QDoubleSpinBox::up-arrow:disabled,
        QDoubleSpinBox::down-arrow:disabled {
            opacity: 0.3;
        }
        /* ================= GENERAL BUTTONS ================= */
        QPushButton {
            background-color: #285B83;
            color: #FFFFFF;
            border: 1px solid #3C83B5;
            border-radius: 7px;
            padding: 7px 13px;
            font-weight: bold;
        }
        QPushButton:hover {
            background-color: #3479AA;
            border: 1px solid #65CFFF;
        }
        QPushButton:pressed {
            background-color: #163D5A;
            border: 2px solid #8BDFFF;
            padding-top: 9px;
            padding-bottom: 5px;
        }
        QPushButton:disabled {
            background-color: #293542;
            color: #718096;
            border: 1px solid #394657;
        }
        /* ================= CONNECT ================= */
        QPushButton[text="Connect"] {
            background-color: qlineargradient(
                x1:0, y1:0, x2:0, y2:1,
                stop:0 #20B982,
                stop:1 #087A59
            );
            color: white;
            border: 1px solid #40E0A0;
            border-radius: 7px;
            padding: 7px 18px;
            font-weight: bold;
        }
        QPushButton[text="Connect"]:hover {
            background-color: #27C995;
            border: 1px solid #75F0BD;
        }
        QPushButton[text="Connect"]:pressed {
            background-color: #07583F;
            border: 2px solid #75F0BD;
            padding-top: 9px;
            padding-bottom: 5px;
        }
        /* ================= DISCONNECT ================= */
        QPushButton[text="Disconnect"] {
            background-color: #A8324A;
            color: white;
            border: 1px solid #F06B82;
            border-radius: 7px;
            padding: 7px 18px;
            font-weight: bold;
        }
        QPushButton[text="Disconnect"]:hover {
            background-color: #C3445D;
            border: 1px solid #FF9AAA;
        }
        QPushButton[text="Disconnect"]:pressed {
            background-color: #702337;
            border: 2px solid #FF9AAA;
            padding-top: 9px;
            padding-bottom: 5px;
        }
        /* ================= REFRESH ================= */
        QPushButton[text="Refresh"] {
            background-color: #285B83;
            border: 1px solid #45A5D9;
        }
        QPushButton[text="Refresh"]:hover {
            background-color: #3479AA;
        }
        QPushButton[text="Refresh"]:pressed {
            background-color: #173B58;
        }
        /* ================= APPLY CUTOFF ================= */
        QPushButton[text="Apply cutoff"] {
            background-color: #087F9F;
            border: 1px solid #36CFFF;
        }
        QPushButton[text="Apply cutoff"]:hover {
            background-color: #119EBD;
            border: 1px solid #83E6FF;
        }
        QPushButton[text="Apply cutoff"]:pressed {
            background-color: #07566E;
        }
        /* ================= APPLY WINDOW ================= */
        QPushButton[text="Apply Window"] {
            background-color: #087F9F;
            border: 1px solid #36CFFF;
        }
        QPushButton[text="Apply Window"]:hover {
            background-color: #119EBD;
            border: 1px solid #83E6FF;
        }
        QPushButton[text="Apply Window"]:pressed {
            background-color: #07566E;
        }
        /* ================= DISABLE LPF ================= */
        QPushButton[text="Disable LPF"] {
            background-color: #995522;
            border: 1px solid #FFB454;
        }
        QPushButton[text="Disable LPF"]:hover {
            background-color: #B76A2C;
            border: 1px solid #FFD08A;
        }
        QPushButton[text="Disable LPF"]:pressed {
            background-color: #663A19;
        }
        /* ================= RESET ZOOM ================= */
        QPushButton[text="Reset Zoom"] {
            background-color: #6746B5;
            border: 1px solid #A78BFA;
        }
        QPushButton[text="Reset Zoom"]:hover {
            background-color: #805DD1;
            border: 1px solid #C4B5FD;
        }
        QPushButton[text="Reset Zoom"]:pressed {
            background-color: #422B7A;
            border: 2px solid #C4B5FD;
            padding-top: 9px;
            padding-bottom: 5px;
        }
        /* ============ DISABLED (serial controls in Simulation mode) ============ */
        QComboBox:disabled {
            background-color: #18222E;
            color: #687789;
            border: 1px solid #293746;
        }
        QComboBox::drop-down:disabled {
            background-color: #1B2733;
            border-left: 1px solid #293746;
        }
        QPushButton[text="Connect"]:disabled,
        QPushButton[text="Disconnect"]:disabled,
        QPushButton[text="Refresh"]:disabled {
            background-color: #1B2733;
            color: #687789;
            border: 1px solid #293746;
        }
        /* ============ DISABLED low-pass group ============ */
        QGroupBox:disabled {
            background-color: #151E2A;
            border: 1px solid #263445;
        }
        QGroupBox::title:disabled {
            color: #5C6B7D;
        }
        QSpinBox:disabled {
            background-color: #18222E;
            color: #687789;
            border: 1px solid #293746;
        }
        QSpinBox::up-button:disabled,
        QSpinBox::down-button:disabled {
            background-color: #18222E;
            border: 1px solid #293746;
        }
        /* ================= LABELS ================= */
        QLabel {
            color: #DCE7F4;
            background: transparent;
        }
        /* ================= STATUS BAR ================= */
        QStatusBar {
            background-color: #1A2635;
            color: #35D49A;
            border-top: 1px solid #30445B;
        }
    """)
    w = MainWindow()
    # Screen too small for the layout (small laptop): restart once with a smaller
    # global scale so that nothing is cut off. QT_SCALE_FACTOR has to be set before
    # the application starts, hence the restart.
    if os.environ.get("FFT_APP_SCALED") != "1":
        scale = w.required_scale()
        if scale < 0.98:
            env = dict(os.environ)
            env["FFT_APP_SCALED"] = "1"
            env["QT_SCALE_FACTOR"] = f"{scale * 0.99:.3f}"
            args = sys.argv[1:] if getattr(sys, "frozen", False) else sys.argv
            try:
                subprocess.Popen([sys.executable] + args, env=env)
                sys.exit(0)
            except OSError:
                pass            # could not restart: continue unscaled
    w.show_in_mode(initial=True)   # starts maximized (the other mode is fullscreen)
    sys.exit(app.exec_())
if __name__=="__main__":
    main()
