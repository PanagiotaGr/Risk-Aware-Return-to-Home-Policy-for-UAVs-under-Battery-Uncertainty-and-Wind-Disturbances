# AMOVFLY external-data screening pilot

Source repository: https://github.com/YujiaoHu/AMOVFLY-Dataset (inspected ref `67069ed00ddbebd62b71aa9bb1272415e9b15ff8`); paper: https://ieeexplore.ieee.org/document/11676393. The README documents 270+ flights across three UAV platforms and relative airflow, battery voltage/current and position. The inspected tree listed 277 ready-data CSVs. This is a separate dataset from CMU, not yet an external validation result.

Select the smallest ready-data CSV by listed size for each of the three platform identifiers (convenience sampling). Fetch complete files and record their Git blob IDs. Apply the same nominal 10 m above initial five-second median altitude rule as the CMU pilot, keeping the first through last qualifying sample; reject non-increasing time, gaps above 2 s, invalid voltage/current/altitude/airspeed or negative discharge current. This selection is not a validated flight-phase detector. Integrate V*I using actual elapsed seconds only for accepted segments.

| Source file | Screen | Result |
|---|---|---|
| UavY_P200A20S8_1 | Accepted by these numeric checks | 187 rows, 37.21 s, 2.750695 Wh, 0.190985 Ah |
| UavR_P400VarAS8_7 | Rejected | 1841 zero-duration consecutive timestamp steps |
| UavG_P0A10VarS2_3 | No eligible segment | Maximum relative altitude 9.9803 m, just below the 10 m threshold |

The short accepted UavY segment is not the whole flight. Its reported battery reading is 0.43 to 0.39 (fraction-like values despite the README describing percent); the correct scale and physical accuracy require validation. The repeated time values in UavR are retained as a quality flag, not silently repaired. The 10 m rule also excludes nominal low-altitude flights. These observations motivate platform-specific, documented preprocessing before running a full benchmark.

Next establish the original timestamp precision and flight-phase selection, platform masses/rotor geometry, payload coding, current signs, sensor conventions and dataset redistribution terms; freeze the CMU-fitted model before testing. Do not copy raw data into this repository; no explicit license was found in the inspected tree. Only derived numerical screening summaries and source pointers are committed. No SoC ground truth, external prediction error, or RTH safety result is claimed.

Reproduction with a locally acquired source snapshot:

```bash
python scripts/screen_amovfly_external_data.py /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_pilot.json
```

Pilot numbers were calculated from the three actual CSVs via an equivalent JavaScript routine; Python execution and CI are pending. Selection rules and convenience sampling are analyst choices.
