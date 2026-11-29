# Servo and power evidence

The configured servo assignments are confirmed in `arm_control/config/arm_calibration.yaml`; the physical model labels, supply and performance have not been inspected. An unpowered arm falling does not distinguish inadequate powered torque from missing active holding torque or poor power delivery.

| Model | Primary source | Published stall data | Interpretation |
|---|---|---|---|
| DS3218 | [DSServo datasheet](https://www.dsservo.com/d_file/DS3218%20datasheet.pdf) | 18 kgf·cm at 5 V; 21.5 kgf·cm at 6.8 V; stall current 1.8/2.2 A respectively | Model/variant must match. No continuous holding rating established. |
| MG996R | [TowerPro product page](https://towerpro.com.tw/product/mg996R/) | 9.4 kgf·cm at 4.8 V; 11 kgf·cm at 6 V; operating range 4.8–6.6 V | Actual unit authenticity/variant and sustained loading remain unverified. |
| DS3235 | No matching primary manufacturer datasheet established | Unknown | Do not substitute PRO/SG variant or reseller values for the owned servo. |

Stall torque is a short-duration limiting condition, not a safe continuous holding budget. These figures do not justify selecting a common supply voltage without verifying every installed actuator. In particular, DS3218's 6.8 V specification does not establish that the MG996R can share that voltage.

The [NXP PCA9685 datasheet](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) describes PWM logic outputs and an output-enable input. Neither is a high-current servo supply switch. The present driver has no relay, OE GPIO integration, voltage/current ADC or encoder input. Software reports these capabilities as unavailable. A separately designed and validated power switch/sensing circuit is needed to acquire them.

Commissioning must measure rail voltage under load, current, temperature, actual pulse/angle mapping, link masses, payload and compact-pose holding behavior before extended loading. Do not deliberately stall joints or remove support to test collapse. Mechanical cradle/counterbalance ideas remain optional until powered measurements show what is needed.
