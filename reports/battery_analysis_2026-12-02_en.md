# Husky A200 Battery Test Analysis Report

## 1. Test overview

| Item | Details |
| --- | --- |
| Test date and time zone | December 2, 2026, Eastern Standard Time (EST) |
| Recording period | 16:12:56–17:30:53, a span of approximately 78 minutes |
| Source data | [ROS 2 bag metadata](../data/battery_test_20261202_161254/metadata.yaml); [SQLite bag file](../data/battery_test_20261202_161254/battery_test_20261202_161254_0.db3) |
| Time covered by energy integration | Approximately 70.9 minutes; recording gaps are excluded |
| Main topics | `/husky/platform/mcu/status/power`, `/husky/platform/bms/state`, `/husky/platform/odom`, and motor and driver temperatures |

![Power, voltage, reported state of charge, and filtered odometry distance](../data/battery_test_20261202_161254/battery_analysis.png)

![Total measured current, three current channels, and integrated charge](../data/battery_test_20261202_161254/current_analysis.png)

The shaded regions mark recording gaps. Power and energy figures in this report come from the MCU power messages. The reported state of charge is the robot's estimate.

## 2. Main results

| Metric | Result |
| --- | ---: |
| Measured energy use during recorded intervals | **57.35 Wh** |
| Measured charge drawn during recorded intervals | **2.22 Ah** |
| Mean power while stationary | **43.7 W** |
| Time classified as moving | **Approximately 73 seconds** |
| Mean power while moving | **219 W** |
| Observed peak power | **Approximately 629 W** |
| Cumulative odometry distance after filtering anomalies | **Approximately 17.9 m** |
| Battery voltage range | **23.81–26.50 V** |
| Highest reported motor / driver temperature | **21.01 °C / 31.23 °C** |

The robot was stationary for most of this test. The data primarily describe idle power use and brief changes in power during movement. They do not support a reliable energy-per-kilometer or continuous-driving range estimate.

## 3. Calculation method

- For the A200, battery voltage is `Power.measured_voltages[0]`. Current is the sum of the three entries in `Power.measured_currents`, corresponding to the MCU and user port, left driver, and right driver. Instantaneous power is calculated as `P = V × I`.
- Adjacent power samples are integrated using the trapezoidal rule: `Wh = Σ[(Pᵢ + Pᵢ₊₁) / 2 × Δt] / 3600`. Current is integrated the same way to obtain Ah. Sample pairs separated by 3 seconds or more are excluded so that a recording gap is not treated as continuous consumption.
- Odometry distance is the sum of planar displacements between adjacent positions. Sample pairs separated by 1 second or more, or by a position change of 1 meter or more, are excluded.
- Movement statistics use the nearest odometry velocity sample. A sample is classified as moving when absolute linear velocity exceeds 0.05 m/s or absolute angular velocity exceeds 0.1 rad/s. It is classified as stationary when absolute linear velocity is below 0.02 m/s and absolute angular velocity is below 0.03 rad/s. Samples between these thresholds are excluded from the two mean-power figures.

## 4. Data quality and limitations

1. **Recording gaps.** The power and odometry topics have a gap of approximately 409 seconds around 16:16:54–16:23:44 and another of approximately 15 seconds around 16:25:24–16:25:39. The 57.35 Wh figure covers only intervals with continuous samples; it is not the total energy used over the full 78-minute span.
2. **Odometry reset.** Across the first gap, the odometry position changes from approximately `(-42.21, 46.06)` to `(0, 0)`, creating a false displacement of approximately 62.5 meters. The unfiltered cumulative position change is approximately 80.4 meters; after excluding the jump and gaps, it is approximately 17.9 meters.
3. **Reported state of charge cannot establish range.** `/bms/state` reports 100% for approximately 98.3% of samples. It briefly falls to approximately 61% before recovering. This value is estimated from voltage using a lookup table and is affected by voltage sag under load. The data also do not confirm the model and configuration of the installed battery. The reported `capacity = 20 Ah` should not be treated as a verified physical battery capacity.
4. **Power measurement coverage needs confirmation.** The three MCU current channels may not include external equipment connected directly to the battery outside those measured circuits. The 57.35 Wh figure is therefore *measured energy use* and may not equal all energy delivered by the battery.
5. **Insufficient driving sample.** The test contains approximately 73 seconds of classified movement and 17.9 meters of filtered odometry distance. Any Wh/km calculation from this sample would be strongly affected by idle consumption, brief accelerations, and odometry error.

Throughout the recording, `charger_connected` was 0 and the emergency-stop topic was `false`. The temperature readings show no substantial rise, although this short-distance test cannot characterize thermal behavior during prolonged driving.

## 5. Conclusion and next test

For this hardware and software configuration, **approximately 44 W** is a useful reference for stationary power. Mean measured power during brief movement was approximately **219 W**. The recording does not contain enough continuous driving to determine driving range.

For the next test, record the installed battery model, series/parallel configuration, payload, ground conditions, and power path of external equipment. Drive continuously over a representative route and keep the bag recording uninterrupted. End the test according to the battery and robot's specified limits. When reporting energy per kilometer, show both total energy use, including idle consumption, and the incremental energy above the stationary baseline. Check odometry against an independent distance measurement.
