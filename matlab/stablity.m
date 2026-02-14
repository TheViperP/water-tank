clc, clear, close all;
%%
s = tf('s');
G = 15.18/(63.25*s + 1);


%% step_impulse_ramp_response
step(G)

figure

subplot(2,1,1)
impulse(G)
grid on
title('Impulse Response')

subplot(2,1,2)
t = 0:0.1:500;
u = t;
lsim(G, u, t)
grid on
title('Ramp Response')

% تعریف زمان و ورودی رمپ
t = 0:0.1:500;
u = t;                       % ورودی رمپ

% شبیه‌سازی پاسخ سیستم
[y, t_out] = lsim(G, u, t);

% رسم نمودار مقایسه‌ای
figure
plot(t, u, 'r--', 'LineWidth', 1.5)       % ورودی رمپ (خط چین قرمز)
hold on
plot(t_out, y, 'b', 'LineWidth', 1.8)     % پاسخ سیستم (خط آبی)
grid on
xlabel('Time (seconds)')
ylabel('Amplitude')
title('Comparison of Ramp Input and System Response')
legend('Ramp Input', 'System Output (Ramp Response)')


%%نمودار صفرو قطب 
figure
pzmap(G)
grid on
title('Pole-Zero Map of the System')

%%تحلیل فرکانسی
figure
margin(G)
set(findall(figure(1),'type','line'),'linewidth',2);

figure
nyquist(G)