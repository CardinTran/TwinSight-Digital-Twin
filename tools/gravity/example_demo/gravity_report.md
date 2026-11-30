# Static gravity study

Every row is an offline analysis configuration, never a robot motion command. Advertised stall torque is not continuous holding capacity. Missing masses remain unknown. Demo warning budgets are arbitrary simulation thresholds.

| Configuration | Payload kg | Print mass scale | Shoulder N m | Elbow N m | Shoulder kgf cm | Verdict |
|---|---:|---:|---:|---:|---:|---|
| CAD_REST | 0 | 0.75 | -0.4862 | -0.3091 | -4.9576 | unverified |
| CAD_REST | 0 | 1 | -0.5065 | -0.3209 | -5.1650 | unverified |
| CAD_REST | 0 | 1.25 | -0.5269 | -0.3327 | -5.3724 | unverified |
| CAD_REST | 0.1 | 0.75 | -0.8085 | -0.5695 | -8.2446 | unverified |
| CAD_REST | 0.1 | 1 | -0.8289 | -0.5814 | -8.4520 | unverified |
| CAD_REST | 0.1 | 1.25 | -0.8492 | -0.5932 | -8.6594 | unverified |
| CAD_REST | 0.25 | 0.75 | -1.2920 | -0.9602 | -13.1750 | unverified |
| CAD_REST | 0.25 | 1 | -1.3124 | -0.9721 | -13.3824 | unverified |
| CAD_REST | 0.25 | 1.25 | -1.3327 | -0.9839 | -13.5899 | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0 | 0.75 | 0.0097 | 0.0097 | 0.0988 | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0 | 1 | 0.0100 | 0.0100 | 0.1024 | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0 | 1.25 | 0.0104 | 0.0104 | 0.1060 | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.1 | 0.75 | 0.0278 | 0.0278 | 0.2838 | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.1 | 1 | 0.0282 | 0.0282 | 0.2874 | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.1 | 1.25 | 0.0285 | 0.0285 | 0.2910 | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.25 | 0.75 | 0.0550 | 0.0550 | 0.5613 | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.25 | 1 | 0.0554 | 0.0554 | 0.5649 | unverified |
| COMPACT_UPRIGHT_ENVELOPE | 0.25 | 1.25 | 0.0557 | 0.0557 | 0.5685 | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0 | 0.75 | -0.6182 | -0.3094 | -6.3036 | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0 | 1 | -0.6449 | -0.3212 | -6.5757 | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0 | 1.25 | -0.6715 | -0.3331 | -6.8477 | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.1 | 0.75 | -0.9859 | -0.5693 | -10.0536 | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.1 | 1 | -1.0126 | -0.5811 | -10.3257 | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.1 | 1.25 | -1.0393 | -0.5930 | -10.5977 | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.25 | 0.75 | -1.5375 | -0.9591 | -15.6786 | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.25 | 1 | -1.5642 | -0.9709 | -15.9507 | unverified |
| EXTENDED_HORIZONTAL_ENVELOPE | 0.25 | 1.25 | -1.5909 | -0.9828 | -16.2227 | unverified |
| PARK | 0 | 0.75 | -0.4862 | -0.3091 | -4.9576 | unverified |
| PARK | 0 | 1 | -0.5065 | -0.3209 | -5.1650 | unverified |
| PARK | 0 | 1.25 | -0.5269 | -0.3327 | -5.3724 | unverified |
| PARK | 0.1 | 0.75 | -0.8085 | -0.5695 | -8.2446 | unverified |
| PARK | 0.1 | 1 | -0.8289 | -0.5814 | -8.4520 | unverified |
| PARK | 0.1 | 1.25 | -0.8492 | -0.5932 | -8.6594 | unverified |
| PARK | 0.25 | 0.75 | -1.2920 | -0.9602 | -13.1750 | unverified |
| PARK | 0.25 | 1 | -1.3124 | -0.9721 | -13.3824 | unverified |
| PARK | 0.25 | 1.25 | -1.3327 | -0.9839 | -13.5899 | unverified |
| HOME | 0 | 0.75 | -0.4595 | -0.3085 | -4.6856 | unverified |
| HOME | 0 | 1 | -0.4786 | -0.3204 | -4.8801 | unverified |
| HOME | 0 | 1.25 | -0.4976 | -0.3322 | -5.0745 | unverified |
| HOME | 0.1 | 0.75 | -0.7715 | -0.5678 | -7.8674 | unverified |
| HOME | 0.1 | 1 | -0.7906 | -0.5796 | -8.0618 | unverified |
| HOME | 0.1 | 1.25 | -0.8097 | -0.5914 | -8.2563 | unverified |
| HOME | 0.25 | 0.75 | -1.2396 | -0.9567 | -12.6399 | unverified |
| HOME | 0.25 | 1 | -1.2586 | -0.9685 | -12.8344 | unverified |
| HOME | 0.25 | 1.25 | -1.2777 | -0.9804 | -13.0288 | unverified |
| TEST | 0 | 0.75 | -0.4733 | -0.3091 | -4.8265 | unverified |
| TEST | 0 | 1 | -0.4930 | -0.3209 | -5.0276 | unverified |
| TEST | 0 | 1.25 | -0.5128 | -0.3327 | -5.2287 | unverified |
| TEST | 0.1 | 0.75 | -0.7912 | -0.5695 | -8.0676 | unverified |
| TEST | 0.1 | 1 | -0.8109 | -0.5814 | -8.2687 | unverified |
| TEST | 0.1 | 1.25 | -0.8306 | -0.5932 | -8.4699 | unverified |
| TEST | 0.25 | 0.75 | -1.2679 | -0.9602 | -12.9293 | unverified |
| TEST | 0.25 | 1 | -1.2877 | -0.9721 | -13.1305 | unverified |
| TEST | 0.25 | 1.25 | -1.3074 | -0.9839 | -13.3316 | unverified |

Signs follow CAD positive joint axes; required static holding torque is the opposite sign. Dynamics, friction, temperature, duty cycle, print anisotropy and servo supply drop are not modeled. Gripper pinch/retention and TurboPi stability remain unverified.

Default model missing data:
