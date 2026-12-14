#ifndef SPECTRUM_H
#define SPECTRUM_H

#include <stdint.h>

#define FFT_SIZE       128u
#define FFT_BINS       65u

/*
 * Digital low-pass filter. The -3 dB point is exactly cutoff_hz.
 * slope_db_dec: 10, 20, 40, 60, 80 or 100 dB per decade
 *               (20 dB/decade = 1st-order Butterworth ... 100 = 5th-order;
 *                10 dB/decade is a half-order approximation).
 */
void LPF_Set(uint8_t enabled, uint32_t cutoff_hz, uint32_t sampling_hz,
             uint16_t slope_db_dec);
void LPF_ProcessBlock(const int16_t *input, int16_t *output, uint16_t length);
void FFT_Process(const int16_t *input, uint16_t *magnitude);

/* FFT window selection. Default after reset: WINDOW_RECT. */
#define WINDOW_RECT     0u
#define WINDOW_HANN     1u
#define WINDOW_HAMMING  2u
#define WINDOW_BLACKMAN 3u
#define WINDOW_FLATTOP  4u
#define WINDOW_COUNT    5u

void FFT_SetWindow(uint8_t id);

/*
 * DC handling of FFT_Process().
 * enable = 0 : the input is transformed as it is (bin 0 shows only the DC
 *              level that is left in the samples).
 * enable = 1 : the average of the 128 samples is removed before the window
 *              is applied, so DC no longer leaks into bins 1, 2, ... and bin 0
 *              reports the REAL DC level: offset_code + average, in ADC codes
 *              (offset_code = the code that was subtracted from the raw ADC
 *              result, 0 for a signed/differential ADC).
 */
void FFT_SetDcReport(int32_t offset_code, uint8_t enable);

/*
 * Raw-input mode (DC mode 1, "Raw ADC"): the samples are unsigned codes
 * (0..4095) with nothing subtracted, so they carry a large DC level. Stage 3 of
 * the FFT is then scaled by 1/2 (to stay inside int16) and the output scale is
 * doubled to compensate. enable = 0 leaves the FFT exactly as it was.
 */
void FFT_SetRawInput(uint8_t enable);

/*
 * DC mode 4 ("mean subtraction, DC not added back"): the window weighted block
 * average is removed before the FFT exactly as with FFT_SetDcReport(.., 1), but
 * bin 0 is NOT overwritten with the DC level, so it only shows what is left
 * after the subtraction (about 0). enable = 0 leaves the FFT as it was.
 */
void FFT_SetDcRemove(uint8_t enable);

#endif