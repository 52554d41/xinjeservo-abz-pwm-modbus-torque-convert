# Interfacing steeringwheel or yoke controllers (MMOS, VNM, EMC, OpenFFBoard) with XINJE servo DS5L1 series

Such kinds of servos can be found cheaply on used market but most of them lack analog torque input and hardware encoder forwarding. Fortunately on some servos we can still read and write these values using modbus-rtu or similar serial protocol, allowing us to make even lower cost direct drive steeringwheel bases. The goal of this project is to make something similar to AC servo OSW but using cheaper servo drives without analog torque input which should lower the build cost massively.

The following code is for XINJE DS5L1 series but it should be applicable for other vendors (with different registers). The read and write operations take 8 + 3.5 characters each which on 115200 baud results in an update rate of 455hz and 151hz on 38400 baud. The driver works on 115200 baud with a 1 metre cable. It might be unstable to go above 115200 although the driver allows much higher baudrates to be used. 

At driver's default 19200 baud the update rate is only 75hz. This is lower than almost all sim engines' FFB update rate and it should not be used. This is assuming the driver itself does not artificially limit our update rate.

Arduino Uno R3 board is used, but any board with same chip can be used, the code does not use Arduino framework. Build with avr-gcc.

Pinouts:

- PD0 RX

- PD1 TX

- PD2 Encoder A

- PD3 Encoder B

- PD4 Encoder Z

- PB0 PWM (use fixed 3khz pwm)

- PB1 DIR

(Arduino pins 0, 1, 2, 3, 4, 8, 9)

It is highly recommended to use emergency stop switch with driver, because the driver operates at mains voltage.


