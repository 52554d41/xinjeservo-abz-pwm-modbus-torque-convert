# Interfacing steeringwheel or yoke controllers (MMOS, VNM, EMC, OpenFFBoard) with XINJE servo DS5L1 series
Such kinds of servos can be found cheaply on used market but most of them lack analog torque input and hardware encoder forwarding. Fortunately on some servos we can read and write these values using modbus-rtu or similar serial protocol. The following code is for XINJE DS5L1 series but it should be applicable for other vendors (with different registers).

The read and write operations take 6 + 3.5 characters each which on 115200 baud results in an update rate of 551hz and 183hz on 38400 baud. The driver works on 115200 baud with a 1 metre cable. It might be unstable to go above 115200 although the driver allows much higher baudrates to be used. 

At driver's default 19200 baud the update rate is only 91hz. This is lower than almost all sim engines' FFB update rate and it should not be used. This is assuming the driver itself does not artificially limit our update rate.

Arduino Uno R3 board is used, but any board with same chip can be used, the code does not use Arduino framework.
