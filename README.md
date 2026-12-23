# 2_channel_wdm

"""
Fast two-channel WDM BER sweep (PC side). Works with ber_logger_fast.ino on the Arduino.

For every bit rate it runs: red alone, green alone, both together, and saves
  rate_XXXXX_red_only.csv / _green_only.csv / _both.csv   one row per bit (unless --no-bit-csv)
  summary.csv        one row per run: errors, BER, Q, levels, noise, threshold, timing, VALID/INVALID
  wdm_summary.csv    one row per rate: alone vs both (Q penalty) and crosstalk both ways
  setup.txt          settings and the calibration at each rate

Setup (once):   pip install pyserial
Run:            python ber_sweep_fast.py COM4 --label wdm_fast
Examples:       python ber_sweep_fast.py COM4 --label quick --bits 20000 --rates 10000 40000 60000
                python ber_sweep_fast.py COM4 --label final60k --bits 1000000 --rates 60000

Fast ADC: --fast auto (default) uses normal ADC up to 30 kbit/s (better Q values) and fast ADC above.
In fast-ADC runs the readings are noisier, so Q reads lower than the real link; error counts stay valid.
Threshold: for each run, halfway between the average 1 and average 0 of that same run (per channel).
A run is INVALID if any bit started late (the Uno could not keep up); its numbers should not be used.
Close the Arduino Serial Monitor first.
"""

// FAST two-channel BER logger (Arduino Uno / Nano) - works together with ber_sweep_fast.py on the PC.
// Same fast method as ber_fast_v3 (Timer1 bit timing, quick 8-bit ADC, optional fast ADC, self-timing,
// late-bit detection), but instead of printing results it streams every raw reading to the PC,
// which saves one CSV per run and works out errors, BER, Q and crosstalk.
//
// Wiring (same as ber_link_2ch / ber_fast_v3):
//   Pin 9  -> RED laser driver control (through 1 kOhm)
//   Pin 10 -> GREEN laser driver control (through 1 kOhm)
//   A0     <- GREEN TIA output through 1 kOhm
//   A1     <- RED TIA output through 1 kOhm
//   GND    -> common ground. Nothing on AREF.  
//
// Don't type in the Serial Monitor with this sketch: close it and run ber_sweep_fast.py.
// Protocol (lines from the PC): r <rate>, n <bits>, m <1|2|3>, f <0|1>, c, g, p
