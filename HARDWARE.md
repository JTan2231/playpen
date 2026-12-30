# Indoor survey quad

The simulator models a **33.12 g** quad with four guarded 35 mm propellers. The
frame measures 66 mm diagonally between motor centers. With the assumed 19 mm
guard radius, the footprint is about 85 × 85 mm.

## Parts to buy or make

Mass is for everything installed in each row. Prices are in USD for the
listed packages. The battery price covers five cells, with one carried in flight.

| Qty fitted | Part and variant | Installed mass | Price |
| ---: | --- | ---: | ---: |
| 1 | [BETAFPV Meteor65 Pro frame, black](https://betafpv.com/products/meteor65-pro-brushless-whoop-frame?variant=39805874602118) | 3.20 g | $4.99 |
| 1 | [BETAFPV Matrix 1S 3IN1, BMI270](https://betafpv.com/products/matrix-1s-brushless-flight-controller-hd?variant=42995716096134) with BT2.0 lead, four 12 A ESCs and 2.4 GHz ELRS receiver | 4.80 g | $39.99 |
| 4 | [BETAFPV 0802 Freestyle 22000KV, 2026](https://betafpv.com/products/0802-brushless-motors-2026?variant=43034730004614) with three-pin plugs and mounting screws | 7.52 g | $39.99 |
| 4 | [Gemfan 1409 white three-blade propellers](https://betafpv.com/products/gemfan-1409-3-blade-propellers-1-0mm-shaft?variant=44067844784262), 35 mm diameter, 1 mm shaft, two CW and two CCW | 0.80 g | $1.99 |
| 1 | [M5Stack TimerCamera U082](https://shop.m5stack.com/products/esp32-psram-timer-camera-ov3660), OV3660, ESP32 Wi-Fi and 8 MB PSRAM | 6.00 g | $15.95 |
| 1 | [SparkFun Qwiic to Grove adapter, 100 mm](https://www.sparkfun.com/qwiic-cable-grove-adapter-100mm.html) as a donor cable | ~2.00 g | $1.95 |
| 1 | [BETAFPV LAVA II 1S LiHV, 280 mAh, 95C, BT2.0](https://betafpv.com/products/lava-ii-1s-battery?variant=42566848807046) | 6.80 g | $19.99 |
| 1 | Homemade plastic camera saddle and fasteners | ~2.00 g | Materials TBD |
| | **Estimated flying mass and parts subtotal** | **33.12 g** | **$124.85** |

Ground equipment adds a [BT2.0 USB-C charger and tester V2](https://betafpv.com/products/bt2-0-battery-charger-and-voltage-tester-v2)
at $6.99 and a [LiteRadio 2 SE, ELRS Mode 2](https://betafpv.com/products/literadio-2-se-radio-transmitter?variant=39537042260102)
at $24.99. The total is **$156.83** before mounting materials, tax and
shipping, assuming an existing computer for mapping.

## Assembly and control

- Fit the four motors in an X with opposite corners spinning alike. Center
  the Matrix on the frame and clip the cell underneath. The 45 × 20 mm
  camera board spans the top with the lens facing between the front guards.
  Check clearance around all four props, cable retention and balance on the
  assembled frame.
- The proposed solder-free build uses stock boards and the **3IN1** controller's
  six-pin SH1.0 housing. The donor cable needs repinning. Transfer its crimped
  contacts for regulated 5 V, ground and crossed UART4 TX/RX. The ESP32 firmware
  must configure GPIO4 and GPIO13 for serial data. Verify contact fit, pin order
  and polarity against the [Matrix wiring diagram](https://cdn.shopify.com/s/files/1/1778/6615/files/Matrix_1S_3IN1_HD_FC_connection_guide.jpg?v=1735895822)
  and [U082 pinout](https://docs.m5stack.com/en/unit/TimerCamera) before applying power.
- The host estimates motion, maps the room and requests body rates and total
  thrust at 40 Hz. The simulated Matrix uses its own gyro to mix four motor
  commands at 240 Hz. The simulator carries RGB8 and IMU samples over TCP
  loopback. Real hardware still needs ESP32 firmware for compressed video,
  timestamped telemetry and translation to Betaflight MSP channel values.
- The simulator drops commands after 100 ms of simulated time. On the Matrix's
  listed Betaflight 4.5.x firmware, [MSP override can hold the last values
  indefinitely](https://betaflight.com/docs/wiki/guides/current/MSP-Companion-Computer-Control).
  Keep arming, takeover and disarming on the independent ELRS radio. Verify
  loss of control and takeover behavior with propellers removed.

## Model assumptions to calibrate

| Area | Current approximation |
| --- | --- |
| [Airframe](robots/vehicles.hpp) | A 40 mm tall box approximates contact and inertia. The [planner](robots/navigation.hpp) adds 10 cm tracking allowance to the 52 mm guard sweep and rounds up to two 12.5 cm cells. |
| [Propulsion](robots/vehicles.cpp) | [BETAFPV's motor chart](https://cdn.shopify.com/s/files/1/1778/6615/files/0802_Brushless_Motors_2026_load_performance.jpg?v=1769069120) uses a 40 mm propeller. Scaling thrust by (35/40)⁴ gives about 1.3 × 10⁻⁸ N/(rad/s)². The 5.9 A limit uses the chart's full-throttle current. Reaction torque, inertia, losses and response time need measurements with the 1409. |
| [Battery](robots/power.hpp) | 3.8 V nominal, 4.35 V full and 1.06 Wh nominal. The 30 mΩ series resistance, discharge curve, 3.0 V cutoff and electronics loads are estimates. Flight time is unverified. |
| [Camera](robots/camera.hpp) | 640 × 480 at 15 fps. The model uses the [technical reference's](https://docs.m5stack.com/en/unit/TimerCamera) 60° diagonal field of view. The shop lists 66.5°. Calibrate the actual lens and [mount](robots/sensors.hpp), currently 8 mm forward, 10 mm right and 9 mm up from the center, tilted 15° down. |
