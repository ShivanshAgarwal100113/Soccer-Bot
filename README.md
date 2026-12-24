# Soccer-Bot
It is a robot build by fusion 360 and 3-d printed that follows an IR ball , basically playing football


It has a 22 cm chassy (circular) 4 25 GA 620 RPM motors 12v . they are in an X format for omni directional movement . we use a cytron motion 2350 rp pro for the robots micro-contoroller witha 11.1v battery with 2200 mA . it has an NXT ir sensor we use for ball detection , a BNO055 for gyro reading and allways heading straight . we use 4 TCS color sensors to detect the white line and not go out of bounds. we are trying to implement a camera (Open MV AE3) for opponent bot detection ,it checks if we can see the goal or not (which is blue or yellow) and if we cant that means the bot is infront of us . 

Move	FR (M1)	BR (M2)	FL (M3)	BL (M4)
Forward	+	+	+	+
Backward	−	−	−	−
Strafe left	+	−	−	+
Strafe right	−	+	+	−

Thankyou 
