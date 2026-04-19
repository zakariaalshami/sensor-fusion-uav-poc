# Multi-Sensor Fusion for UAV Navigation (Kalman Filter PoC)

**Sensor Fusion using Kalman Filter: IMU + Vision + Barometer for GPS-Denied Autonomous Flight**

## Overview
PoC: Kalman Filter for UAV navigation without GPS. Fuses IMU + Vision + Barometer.

### Performance
- **XY Error:** ~0.15-0.3m (10Hz fusion)
- **Altitude:** ±0.2m (barometer+vision)
- **Latency:** <50ms (Edge-ready)

### Sensors
| Sensor | Rate | Noise |
|--------|------|-------|
| IMU | 100Hz | ±0.1 m/s² |
| Vision | 10Hz | ±0.5m |
| Barometer | 100Hz | ±0.2m |

## Quick Start
```python
from sensor_fusion_kalman import KalmanFilterUAV
import numpy as np

kf = KalmanFilterUAV(dt=0.01)
for i in range(1000):
    kf.predict(np.array([0.1, 0.05, -9.81]))
    if i % 10 == 0:
        kf.update_vision(np.array([5.0, 3.2, 10.5]))
    kf.update_baro(10.5)
```

## Use Cases
- Indoor Drone Navigation (GPS-denied)
- Autonomous Aircraft (backup navigation)
- Search & Rescue UAV
- Edge Autonomy

## Files
- sensor_fusion_kalman.py - Kalman Filter
- sensor_fusion_results.png - Performance plots

---
Author: Zakaria Al-Shami | Aerospace + AI Autonomy | Status: PoC Complete ✅
