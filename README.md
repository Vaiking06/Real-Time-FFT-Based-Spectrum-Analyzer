# Real-Time-FFT-Based-Spectrum-Analyzerr — PSoC 5LP

A real-time, fixed-point **128-point FFT spectrum analyzer** built around the **CY8CKIT-059 (PSoC 5LP)** development board, with a Python desktop application for live spectrum visualization, configuration, measurement, and performance monitoring.

The embedded design uses **two hardware-triggered SAR ADCs in an interleaved arrangement**, DMA-based acquisition, fixed-point signal processing, and DMA-driven UART transmission. The PC application receives and decodes the spectrum packets and presents the results through a PyQt5/PyQtGraph interface.

![PSoC FFT Spectrum Analyzer desktop application](Captures/FFT_App_Capture_2026-12-11_16-01-34.png)

> **Project report:** `Report/FFT_Spectrum_Analyzer_Project_Report.pdf`  
> **Embedded IDE:** PSoC Creator 4.4  
> **PC application:** `spectrum_analyzer_ADC.py`

---

## Highlights

- 128-point real-input FFT using fixed-point arithmetic.
- Two interleaved SAR ADCs to increase aggregate sampling throughput.
- Hardware-triggered ADC conversions and DMA-based circular acquisition buffers.
- Configurable ADC resolution: 8-bit, 10-bit, and 12-bit.
- Resolution-aware spectrum packet encoding to reduce UART payload size.
- DMA-driven UART transmission with buffering and TX decimation.
- Configurable digital Butterworth low-pass filter before FFT processing.
- Selectable FFT windows: Rectangle, Hann, Hamming, Blackman, and Flat Top.
- Multiple DC-handling modes.
- Python GUI with live spectrum display, simulation mode, peak readout, measurement tools, and performance statistics.

## System architecture

```text
                   CY8CKIT-059 / PSoC 5LP
 ┌──────────────────────────────────────────────────────────────┐
 │                                                              │
 │  Analog input                                                │
 │      │                                                       │
 │      ▼                                                       │
 │  Sample clock + phase control                                │
 │      │                                                       │
 │      ├──────────────► ADC 1 ──► DMA acquisition buffer ──┐   │
 │      │                                                   ├─► │
 │      └──────────────► ADC 2 ──► DMA acquisition buffer ─┘    │
 │                                                │             │
 │                                      Sample interleaving     │
 │                                                │             │
 │                                      DC handling / LPF       │
 │                                                │             │
 │                                      128-point fixed-point   │
 │                                             FFT              │
 │                                                │             │
 │                                      Packet formatting       │
 │                                                │             │
 │                                      UART TX using DMA       │
 └────────────────────────────────────────────────┼─────────────┘
                                                  │ USB-UART
                                                  ▼
 ┌──────────────────────────────────────────────────────────────┐
 │                         PC application                       │
 │                                                              │
 │  Serial packet reception → Packet decoding → ADC scaling     │
 │                                      │                       │
 │                              PyQt5 / PyQtGraph GUI           │
 │                                      │                       │
 │                     Live spectrum / peaks / measurements     │
 └──────────────────────────────────────────────────────────────┘
```

## Repository structure

The repository is organized as follows. **Keep the PSoC Creator workspace and its `.cydsn` project directory together**; do not move `myProject` out of the `.cydsn` folder because the Creator project references those source files through its project configuration.

```text
PSoC5LP-FFT-Spectrum-Analyzer/
│
├── README.md
├── .gitignore
├── requirements.txt
│
├── spectrum_analyzer_ADC.py
│
├── FFT_Spectrum_Analyzer_Interleaving/
│   ├── FFT_Spectrum_Analyzer_Final.cywrk
│   │
│   └── Design01.cydsn/
│       ├── Design01.cyprj
│       ├── TopDesign/
│       │   └── TopDesign.cysch
│       ├── myProject/
│       │   ├── Source Files/
│       │   │   ├── main.c
│       │   │   ├── hal.c
│       │   │   ├── spectrum.c
│       │   │   └── uart_protocol.c
│       │   └── Header Files/
│       │       ├── hal.h
│       │       ├── spectrum.h
│       │       └── uart_protocol.h
│       ├── Generated_Source/       (PSoC Creator generated files, if retained)
│       └── other PSoC Creator project/configuration files
│
├── Captures/
│   ├── FFT_App_Capture_*.png
│   └── FFT_Screenshots.txt
│
├── 8Bit_Timings.png
├── 10Bit_Timings.png
├── 12Bit_Timings.png
├── Rates.xlsx
│
└── Report/
    └── FFT_Spectrum_Analyzer_Project_Report.pdf
```

The tree above shows the recommended repository layout. The actual PSoC Creator project files are the ones supplied in `FFT_Spectrum_Analyzer_Interleaving/`; retain all required `.cywrk`, `.cydsn`, `.cyprj`, `TopDesign`, and component/configuration files from that project.

---

## Hardware and software

### Hardware

- Infineon/Cypress CY8CKIT-059 development board.
- PSoC 5LP device: CY8C5888LTI-LP097.
- Analog signal connected to the configured ADC input.
- USB connection through the board's onboard KitProg USB-UART interface.

**Input range:** The supplied hardware configuration is single-ended, 0 to 2.048 V. For a zero-centred AC signal, bias the waveform around 1.024 V and ensure the input remains within the configured range.

### Embedded development environment

- PSoC Creator 4.4.
- PSoC Creator workspace: `FFT_Spectrum_Analyzer_Final.cywrk`.
- PSoC project: `Design01.cyprj`.
- Firmware source files are maintained in the project's `myProject/Source Files` and `myProject/Header Files` directories.

### PC application

- Python 3.10 or newer recommended.
- PyQt5
- PyQtGraph
- NumPy
- pySerial

Install dependencies:

```bash
python -m venv .venv
```

Activate the environment:

**Windows PowerShell**
```powershell
.venv\Scripts\Activate.ps1
```

Install packages and launch the application:

```bash
python -m pip install -r requirements.txt
python spectrum_analyzer_ADC.py
```

---

## Running the project

### 1. Build and program the PSoC

1. Install PSoC Creator 4.4.
2. Open `FFT_Spectrum_Analyzer_Interleaving/FFT_Spectrum_Analyzer_Final.cywrk`.
3. Open the `Design01` project if it is not opened automatically.
4. Build the project.
5. Connect the CY8CKIT-059 board through its onboard KitProg USB connection.
6. Program the PSoC 5LP.

Keep the source files in `Design01.cydsn/myProject/` in their original relative locations.

### 2. Start the PC application

1. Activate the Python virtual environment.
2. Run `python spectrum_analyzer_ADC.py`.
3. Select **Serial (PSoC)** mode.
4. Select the KitProg USB-UART COM port.
5. Select the baud rate configured for the firmware. The supplied GUI defaults to **2,000,000 baud**.
6. Set the desired sampling frequency, ADC resolution, TX decimation, DC/FFT input mode, and FFT window.
7. Connect and apply an input signal within the ADC input range.

The GUI also provides a **Simulation** mode, which can be used without connecting the PSoC board.

---

## Embedded implementation

### Interleaved ADC acquisition

Two SAR ADC instances are triggered on alternating sample instants using a phase-control signal. ADC 1 captures the even-indexed samples and ADC 2 captures the odd-indexed samples. Each ADC therefore operates at half the aggregate sampling frequency.

The two ADC result streams are transferred to separate RAM buffers using DMA. The firmware interleaves the samples to reconstruct each time-domain block before filtering and FFT processing.

### DMA-based acquisition

The acquisition path uses circular DMA buffers. DMA completion interrupts perform minimal bookkeeping, while block interleaving and signal processing are handled by the main firmware loop. The firmware checks buffer ownership/overrun conditions and accounts for blocks that cannot safely be processed.

### Fixed-point FFT and signal processing

Each block contains 128 time-domain samples. The real-input transform produces 65 one-sided spectrum bins, from DC through the Nyquist bin:

\[
f_k = k\frac{F_s}{128}, \qquad k=0,\ldots,64
\]

The embedded implementation uses fixed-point arithmetic. Windowing and coherent-gain correction are applied to support meaningful amplitude display. The available windows are:

- Rectangle
- Hann (Hanning)
- Hamming
- Blackman
- Flat Top

The firmware also supports configurable DC handling and a digital Butterworth low-pass filter before FFT computation.

### UART packet transfer and TX decimation

Spectrum data is packetized and transmitted through UART using DMA. The firmware supports resolution-dependent spectrum representations to reduce the number of bytes sent for lower-resolution data.

TX decimation controls how frequently completed spectra are sent to the PC. **Decimation reduces communication traffic; it does not change the PSoC's FFT generation rate.** For example, sending one out of every ten spectra reduces the PC delivery rate while the PSoC continues to generate spectra.

---

## PC application features

### Input and operating modes

- Serial (PSoC) mode for live hardware data.
- Simulation mode for testing the GUI without hardware.
- COM-port selection and refresh.
- Configurable UART baud rate.
- Connection status and stream monitoring.

### Spectrum visualization

- 65 one-sided bins from a 128-point real-input FFT.
- Line, Stem, and Bars plot styles.
- Monochromatic Yellow, Cyberpunk (Frequencies), and Inferno (Amplitudes) themes.
- Volts peak, Volts RMS, ADC counts, and dBFS display scales.
- Zoom, pan, and reset-zoom controls.
- Adjustable plot sharpness/interpolation where supported by the selected style.
- Mouse-hover frequency and amplitude readout.
- Top-peaks summary with frequency and amplitude values.

### Signal and FFT configuration

- Sampling-frequency control.
- ADC resolution selection (8-bit, 10-bit, and 12-bit).
- TX decimation control.
- DC / FFT input modes:
  1. Raw ADC
  2. Midpoint subtraction
  3. Mean subtraction
  4. Mean subtraction without DC restoration
- FFT window selection.
- Configurable PSoC digital low-pass filter, including cutoff frequency and slope.

### Measurement and analysis

- Optional frequency and amplitude measurement.
- Reference signal selection for DC, sine, triangle, and square waveforms.
- Expected-versus-measured amplitude display and percentage error.
- Raw-bin and interpolated amplitude measurement modes.
- Top-peaks display.
- PSoC spectrum update rate and PC receive rate monitoring.
- PSoC and PC performance-score display.

---

## Performance

The project performance metric is defined as:

\[
\boxed{S = F_s \times R_{\mathrm{FFT}}}
\]

where:

- \(F_s\) is the supported sampling frequency in samples per second.
- \(R_{\mathrm{FFT}}\) is the number of complete spectra generated per second on the PSoC.

The **PSoC spectrum update rate** is the rate used for the official performance score. The PC receive rate is a separate end-to-end delivery metric and can be lower due to UART bandwidth, TX decimation, and PC-side processing/display limits.

### Recorded performance examples

| Test configuration | Sampling frequency | PSoC update rate | PSoC score |
|---|---:|---:|---:|
| 8-bit, TX decimation 1:64 | 2.571429 MS/s | 3,381 spectra/s | 8,694.00 Million |
| 8-bit, transmit all frames | 2.571429 MS/s | 3,131 spectra/s | 8,051.14 Million |
| 12-bit, transmit all frames | 2.000 MS/s | 2,957 spectra/s | 5,914.00 Million |
| 8-bit, TX decimation 1:64 | 493.151 kS/s | 3,544 spectra/s | 1,747.73 Million |

The highest recorded performance score and highest recorded spectrum update rate occur at different operating points. The table reports measured examples from the supplied test captures; it does not imply that every configuration reaches the same throughput.

### Measured execution times

| ADC resolution | Average FFT calculation time | Average UART TX DMA handoff time |
|---|---:|---:|
| 8-bit | 220 µs | 359 µs |
| 10-bit | 226 µs | 444 µs |
| 12-bit | 239 µs | 524 µs |

The UART TX timing is the measured DMA handoff interval up to the point at which the final byte is copied into the UART FIFO. It is not the complete physical serialization time of the final UART bits.

The timing screenshots are provided as `8Bit_Timings.png`, `10Bit_Timings.png`, and `12Bit_Timings.png`.

---

## Demonstration captures

The `Captures/` directory contains the GUI screenshots used to demonstrate the project, including:

- 12-bit sine, square, and triangle waveforms.
- Different visualization themes and plot styles.
- LPF disabled and enabled at different cutoff frequencies and slopes.
- An off-bin frequency test.
- High-sampling-frequency and high-spectrum-update-rate operating points.
- Different ADC resolutions and TX-decimation settings.

`Captures/FFT_Screenshots.txt` provides the test conditions associated with the numbered screenshots.

The project evaluation targets are:

- Amplitude error within ±10% for significant spectral components.
- Frequency error within ±1 FFT frequency bin.
- Demonstration of the configurable digital LPF and its effect on the displayed spectrum.

The supplied captures serve as the visual demonstration evidence for the tested cases.

---

## Project report

The accompanying report is named:

`FFT_Spectrum_Analyzer_Project_Report.pdf`

It documents the problem statement, hardware and software architecture, acquisition and processing methodology, firmware optimizations, UART protocol, PC application functionality, performance measurement method, measured results, and demonstration evidence.

---

## Repository contents

| Path | Description |
|---|---|
| `spectrum_analyzer_ADC.py` | Python desktop application |
| `requirements.txt` | Python dependencies |
| `FFT_Spectrum_Analyzer_Interleaving/` | PSoC Creator workspace and firmware project |
| `Design01.cydsn/myProject/` | User-written embedded C source and header files |
| `Design01.cydsn/TopDesign/` | PSoC Creator hardware schematic |
| `Captures/` | GUI and spectrum demonstration screenshots |
| `8Bit_Timings.png`, `10Bit_Timings.png`, `12Bit_Timings.png` | Debugger timing captures |
| `Rates.xlsx` | Recorded sampling/update-rate data |
| `Report/` | Final project report PDF |

---

## Notes

- The supplied project is configured for the CY8CKIT-059 / PSoC 5LP hardware. Porting it to another board requires checking the pin assignments, clock configuration, ADC configuration, and UART routing.
- The firmware contains board-specific clock calibration. A different physical board may require recalibration for accurate frequency reporting.
- The analog input must remain within the configured ADC range.
- The UART packet format does not include a CRC; this is a possible future improvement.

## Authors

- **Vaikunth R** — IMT2023566
- **Shudharshan A** — IMT2023602


## License

This project is licensed under the [MIT License](LICENSE).

Copyright (c) 2026 Vaikunth R and Shudharshan A.

The MIT License applies to the original work contributed by the project authors. Third-party libraries, vendor-provided components, and other externally sourced materials remain subject to their respective licenses and terms.

