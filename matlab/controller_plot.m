clc ;clear ; close all;

s = tf('s');

G =  3*15.18/(63.25*s+1) ;
T_p = feedback(G, 1);
figure
step(T_p)


k = 3;
ki = 1.2;
c1 = ki/s+k;
T_pi = feedback(G*c1, 1);
figure;
step(T_pi);
title('step response of pi controlled system');


k = 3;
kp = 0.1;
c2 = k+kp*s;
T_pd = feedback(G*c2, 1);
figure;
step(T_pd);
title('step response of pd controlled system');

k = 3.5;
kp = 0.1;
ki = 1.5;
c2 = k + ki/s + kp*s;
T_pid = feedback(G*c2, 1);
figure;
step(T_pid);
title('step response of pid controlled system');