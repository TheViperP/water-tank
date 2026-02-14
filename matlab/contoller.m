clc;clear ; close all;

%% P
% تعریف سیستم
num = 15.18;
den = [63.25, 1];
Gp = tf(num, den);

% 1. کنترل‌کننده P (جدید)
Kp_new = 5;
Gc_P = pid(Kp_new, 0, 0);
Sys_P = feedback(Gc_P * Gp, 1);

% 2. کنترل‌کننده PID (طراحی قبلی - فرضی)
% (جایگذاری مقادیر بهینه شده قبلی شما)
Kp_pid = 16.4; Ki_pid = 20.6; Kd_pid = 1; 
Gc_PID = pid(Kp_pid, Ki_pid, Kd_pid);
Sys_PID = feedback(Gc_PID * Gp, 1);

% شبیه‌سازی پله
t = 0:0.01:10;
[y_p, t_p] = step(Sys_P, t);
[y_pid, t_pid] = step(Sys_PID, t);

% رسم نمودار
figure;
plot(t_p, y_p, 'r', 'LineWidth', 2); hold on;
yline(1, 'k:'); % خط مرجع
title(' P ');
xlabel('Time (s)');
ylabel('Output');
grid on;

% نمایش مشخصات P
stepinfo(Sys_P)
%% PD
% 1. تعریف سیستم Plant
num_p = 0.24;
den_p = [1 0.01581];
Gp = tf(num_p, den_p);

% 2. تعریف کنترلر PD طراحی شده
% Kp = 5.1, Kd = 1
Kp = 1;
Kd = 0.1;
Gc_pd = tf([Kd Kp], 1); % فرمت Kd*s + Kp

% 3. تشکیل سیستم حلقه بسته
T_pd = feedback(Gc_pd * Gp, 1);

% 4. نمایش پاسخ پله
figure
step(T_pd);
title('Step Response with Designed PD Controller');
grid on;

% 5. بررسی دقیق پارامترها
info = stepinfo(T_pd);
disp('--------------------------------');
disp(['Settling Time (Target < 5s): ', num2str(info.SettlingTime)]);
disp(['Overshoot (Target > 0%): ', num2str(info.Overshoot)]);
disp('--------------------------------');

%% PI

% 1. Plant
num_p = 0.24;
den_p = [1 0.01581];
Gp = tf(num_p, den_p);

% 2. PI Controller Calculation
% Target: s^2 + 2.2s + 4 = 0
omega_n = 2;
zeta = 0.55;

Ki = (omega_n^2) / 0.24;
Kp = (2*zeta*omega_n - 0.01581) / 0.24;

disp(['Calculated Kp: ', num2str(Kp)]);
disp(['Calculated Ki: ', num2str(Ki)]);

% 3. Build PI Controller
Gc_pi = tf([Kp Ki], [1 0]); % (Kp*s + Ki) / s

% 4. Closed Loop System
T_pi = feedback(Gc_pi * Gp, 1);

% 5. Step Response
figure
step(T_pi);
title('Step Response with PI Controller (High Overshoot expected)');
grid on;

% 6. Info
info = stepinfo(T_pi);
disp('--------------------------------');
disp(['Overshoot: ', num2str(info.Overshoot), '%']);
disp(['Settling Time: ', num2str(info.SettlingTime), 's']);
disp(['Steady State Error: ', num2str(1 - dcgain(T_pi))]); % Should be 0
disp('--------------------------------');



% Plant
Gp = tf(0.24, [1 0.01581]);

% --- طراحی قبلی (Overshoot ~ 27%) ---
Kp_old = 9.1;
Ki_old = 16.67;
Gc_old = tf([Kp_old Ki_old], [1 0]);
T_old = feedback(Gc_old * Gp, 1);

% --- طراحی جدید (اصلاح شده برای کاهش Overshoot) ---
% Zeta raised to 0.7 to compensate for Zero
Kp_new = 11.6;
Ki_new = 16.67;
Gc_new = tf([Kp_new Ki_new], [1 0]);
T_new = feedback(Gc_new * Gp, 1);

% --- رسم نمودار ---
figure
step(T_old, 'b--', T_new, 'r');
legend('Old PI (Zeta=0.55)', 'New PI (Zeta=0.7)');
grid on;
title('Comparison of PI Controllers');

% --- بررسی دقیق ---
info_new = stepinfo(T_new);
disp('-------------------------------------');
disp('نتایج طراحی اصلاح شده (New PI):');
disp(['Overshoot: ', num2str(info_new.Overshoot), ' % (هدف: بین ۱۰ تا ۲۰)']);
disp(['Settling Time: ', num2str(info_new.SettlingTime), ' s (هدف: کمتر از ۵)']);
disp('-------------------------------------');


% 1. Plant
num_p = 0.24;
den_p = [1 0.01581];
Gp = tf(num_p, den_p);

% 2. PI Controller Design (Third Iteration)
% Zeta = 0.8, Omega_n = 2
Kp_final = 13.267;
Ki_final = 16.667;

Gc_pi = tf([Kp_final Ki_final], [1 0]); 

% 3. Closed Loop System
T_pi = feedback(Gc_pi * Gp, 1);

% 4. Simulation
figure
step(T_pi);
title('Final Optimized PI Controller Step Response');
grid on;

% 5. Performance Check
info = stepinfo(T_pi);
disp('========================================');
disp(['Kp: ', num2str(Kp_final)]);
disp(['Ki: ', num2str(Ki_final)]);
disp('----------------------------------------');
disp(['Overshoot Target (10% - 20%): ', num2str(info.Overshoot), ' %']);
disp(['Settling Time Target (< 5s): ', num2str(info.SettlingTime), ' s']);
disp(['Steady State Error: ', num2str(abs(1 - dcgain(T_pi)))]);
disp('========================================');

%% PID

% Plant
Gp = tf(0.24, [1 0.01581]);

% --- 1. Successful PI Design (From Phase 2) ---
Kp_pi = 13.267;
Ki_pi = 16.667;
Gc_pi = tf([Kp_pi Ki_pi], [1 0]);
T_pi = feedback(Gc_pi * Gp, 1);

% --- 2. PID Design (Combining PD Kd=1 logic with PI Target) ---
% Kd from PD Phase = 1
Kd_pid = 1;
% Calculated to match Zeta=0.8, Wn=2 considering Kd effect
Kp_pid = 16.467;
Ki_pid = 20.667;

Gc_pid = tf([Kd_pid Kp_pid Ki_pid], [1 0]);
T_pid = feedback(Gc_pid * Gp, 1);

% --- Simulation & Plot ---
figure
step( T_pid);
grid on;
title(' PID');

% --- Detailed Info ---
info_pid = stepinfo(T_pid);
disp('========================================');
disp('نتایج طراحی کنترل‌کننده PID:');
disp(['Kp: ', num2str(Kp_pid)]);
disp(['Ki: ', num2str(Ki_pid)]);
disp(['Kd: ', num2str(Kd_pid)]);
disp('----------------------------------------');
disp(['Overshoot (Target 10-20%): ', num2str(info_pid.Overshoot), ' %']);
disp(['Settling Time (Target < 5s): ', num2str(info_pid.SettlingTime), ' s']);
disp(['Steady State Error: ', num2str(abs(1 - dcgain(T_pid)))]);
disp('========================================');

