# Native Teensy I2C subset

Source: https://github.com/Richard-Gemmell/teensy4_i2c/tree/4977ebb4b29408bd591956c855b026bde2a25596
(v1.1.0, MIT). Retained `i2c_driver.h`, the three `imx_rt1060/` files and license.
The upstream Wire replacement is deliberately absent: existing sensor libraries
still link PJRC Wire. Never operate both drivers on the same port concurrently.
Exo initializes this transport AFTER joint/IMU constructors. Current production
code does not call the legacy IMU I2C read methods during control.

Local patch: `begin()` calls `end()`; `end()` resets software state/buffer/error
after disabling/resetting hardware. This allows bounded foreground timeout
recovery even when STOP never arrives. No DMA is used. ISR work is FIFO bounded.

Hardware timing, stuck-line recovery and bus electrical behavior require bench
verification. Setting `REAL_TIME_I2C_ASYNC=0` restores the old blocking path.
