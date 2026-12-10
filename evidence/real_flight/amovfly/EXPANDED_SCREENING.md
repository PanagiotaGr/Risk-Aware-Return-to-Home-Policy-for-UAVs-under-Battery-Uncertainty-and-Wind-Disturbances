# Expanded AMOVFLY screening

Source: [AMOVFLY](https://github.com/YujiaoHu/AMOVFLY-Dataset), inspected ref `67069ed00ddbebd62b71aa9bb1272415e9b15ff8`. Select the four smallest ready-data CSVs by listed file size per platform from the 277 listed files, including all three earlier pilot files. Apply the same strict screening and integration criteria as the pilot. All 12 complete CSV contents and blob identifiers were retrieved; numerical summaries were calculated directly from them with the equivalent JavaScript routine. No raw files are redistributed.

Nine accepted segments contain 17496 selected rows over 3791.346 seconds, totaling 263.833724 Wh and 17.923786 Ah across different flights. These totals do not represent one battery.

| Platform | Accepted / screened | Mean power range (W) |
|---|---:|---:|
| Y | 4/4 | 212.31–266.12 |
| R | 2/4 | 218.61–252.64 |
| G | 3/4 | 264.52–310.19 |

The rejected R ready-data segment has 1841 zero-duration consecutive steps. Its corresponding raw file (see manifest) also contains 2033 zero-duration steps over the entire 2551-row record. It uses integer-second timestamps; the original higher-precision times cannot be recovered from this file alone. No synthetic timing was inserted. Another R segment contains 85 missing or invalid airflow values, and one G flight never crosses the 10 m relative-altitude rule. These are screening exclusions, not evidence that the underlying flights were unsuccessful. The 10 m heuristic and size-based selection introduce selection bias. The 12 files are not a representative sample of the dataset.

Reproduce with the screening script and expanded manifest:

```bash
python scripts/screen_amovfly_external_data.py /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_expanded.json
```

The Python script outputs additional quality fields. The manifest contains the selected subset of computed fields and raw timestamp audit. Independent energy-prediction validation still requires platform geometry/masses, sensor convention confirmation and a frozen transfer protocol. No prediction error, absolute SoC, or RTH safety inference. Python reproduction awaits CI.
