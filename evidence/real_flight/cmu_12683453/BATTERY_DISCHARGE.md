# Measured battery discharge across flight segments

Source: [CMU 12683453](https://doi.org/10.1184/R1/12683453), the original user-provided archive. Reused the 195 flight IDs and date split from flight_metrics.csv (148 train, 47 test). The same altitude and gap selection is applied. Every integrated energy value was checked against previous evidence.

The CSV documentation specifies volts and amperes; selected CSV segments have nonnegative discharge current. Raw ROS BatteryState documentation instead uses negative discharge current; this script does not read raw ROS logs. Charge in Ah and energy in Wh are integrated by trapezoidal quadrature of I and V*I respectively. Voltage drop is median of the first five seconds minus median of the final five seconds of each segment, not open-circuit voltage or a controlled load-step measurement.

| Quantity | Min | Median | Max |
|---|---:|---:|---:|
| charge_ah | 0.4471 | 0.8085 | 1.5825 |
| energy_wh | 10.1268 | 17.9808 | 34.7864 |
| mean_power_w | 444.8562 | 523.1070 | 599.7468 |
| voltage_drop_v | -1.3748 | 0.4557 | 1.1162 |
| min_voltage_v | 18.8108 | 20.9218 | 23.1391 |
| max_current_a | 27.1474 | 37.5165 | 44.8719 |

Total across separate segments: 163.102655 Ah and 3577.559100 Wh. These totals aggregate many flights, not a single battery discharge. Negative voltage drop values indicate recovery/increase in terminal voltage between selected windows, not charge gain. No absolute initial SoC, usable capacity, battery health, or remaining energy is established.

Reproduce:

```bash
python scripts/analyze_battery_discharge.py /path/to/12683453.zip evidence/real_flight/cmu_12683453/flight_metrics.csv results/battery
```

Local analysis executed successfully with NumPy and Python. The committed script differs only by a blank line for formatting. CSV transferred through parsed-table extraction (last-digit differences possible); the committed summary was recomputed from that CSV and aggregate energy and charge verified. CI and reproduction in the repository are pending. The 5 s voltage windows are analyst-selected. No change to operational RTH policy or safety claims.
