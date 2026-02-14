clc; clear; close all;

%% 1. تعریف سیستم و کنترلر (فرض شده)
% تابع تبدیل مخزن آب (مثال: سیستم مرتبه اول)
Gs = tf(1, [5 1]); 

% طراحی یک کنترلر PID ساده (می‌توانید کنترلر خودتان را جایگزین کنید)
Kp = 3; Ki = 0.5; Kd = 0;
Cs = pid(Kp, Ki, Kd);

% سیستم حلقه بسته بدون نویز و فیلتر
Sys_CL = feedback(Cs*Gs, 1);

%% 2. شبیه‌سازی نویز و اغتشاش (پاسخ به بند 1 و 2 تصویر)
t = 0:0.1:50; % بردار زمان

% ورودی مرجع (تغییر سطح آب مطلوب)
ref = ones(size(t)); 
ref(1:100) = 0; % شروع پله در ثانیه 10

% ساخت نویز گوسی (تلاطم آب)
noise_variance = 0.05;
noise = noise_variance * randn(size(t));

% ساخت اغتشاش پله (ریختن ناگهانی آب در ثانیه 25)
disturbance = zeros(size(t));
disturbance(t >= 25) = 0.5; 

% شبیه‌سازی با lsim
% در حلقه بسته: Output = (G*C)/(1+G*C)*Ref + G/(1+G*C)*Dist - (G*C)/(1+G*C)*Noise
% ساده‌تر است که حلقه را دستی در سیمولینک یا با کد زیر بسازیم:

y = zeros(size(t));
u = zeros(size(t));
dt = t(2)-t(1);
% حالت‌های اولیه
integral_error = 0;
prev_error = 0;

% حلقه شبیه‌سازی دستی برای اعمال دقیق نویز و اغتشاش
for i = 2:length(t)
    % خواندن سنسور (همراه با نویز)
    sensor_val = y(i-1) + noise(i);
    
    % محاسبه خطا
    error = ref(i) - sensor_val;
    
    % کنترلر PID (گسسته ساده)
    integral_error = integral_error + error * dt;
    derivative_error = (error - prev_error) / dt;
    control_signal = Kp*error + Ki*integral_error + Kd*derivative_error;
    
    % اعمال اغتشاش به ورودی پلنت
    plant_input = control_signal + disturbance(i);
    
    % شبیه‌سازی پلنت (با استفاده از step response گسسته یا تقریب)
    % برای سادگی در کد، از معادله تفاضلی سیستم 1/(5s+1) استفاده می‌کنیم:
    % 5*dy/dt + y = u  -->  y(i) = y(i-1) + (dt/5)*(u - y(i-1))
    y(i) = y(i-1) + (dt/5) * (plant_input - y(i-1));
    
    u(i) = control_signal;
    prev_error = error;
end

% رسم نتایج بخش اول
figure(1);
subplot(2,1,1);
plot(t, ref, 'k--', 'LineWidth', 1.5); hold on;
plot(t, y, 'b', 'LineWidth', 1.5);
title('System Response with Noise and Disturbance (No Filter)');
legend('Reference', 'Water Level');
grid on;

subplot(2,1,2);
plot(t, u, 'r');
title('Control Signal (Notice the Chattering due to Noise)');
xlabel('Time (s)'); grid on;


%% 3. تحلیل اثر فیلتر و کاهش حاشیه فاز (پاسخ به بند 3 و پاراگراف آخر)

% تعریف یک فیلتر پایین‌گذر: F(s) = a / (s+a)
a = 1; % فرکانس قطع (هرچه کمتر باشد، فیلتر قوی‌تر اما تاخیر بیشتر)
Filter = tf(a, [1 a]);

% سیستم حلقه باز اصلی (بدون فیلتر)
L_original = Cs * Gs;

% سیستم حلقه باز جدید (با فیلتر در مسیر فیدبک)
L_filtered = Cs * Gs * Filter;

figure(2);
bode(L_original, 'b', L_filtered, 'r--');
grid on;
legend('Original Loop', 'Filtered Loop');
title('Bode Plot Analysis: Effect of Filter on Phase Margin');

% محاسبه دقیق حاشیه فاز
[Gm_orig, Pm_orig, Wcg_orig, Wcp_orig] = margin(L_original);
[Gm_filt, Pm_filt, Wcg_filt, Wcp_filt] = margin(L_filtered);

fprintf('--- تحلیل پایداری ---\n');
fprintf('حاشیه فاز اصلی (بدون فیلتر): %.2f درجه\n', Pm_orig);
fprintf('حاشیه فاز با فیلتر: %.2f درجه\n', Pm_filt);
fprintf('میزان کاهش حاشیه فاز (تاخیر ایجاد شده): %.2f درجه\n', Pm_orig - Pm_filt);

if Pm_filt < Pm_orig
    disp('نتیجه: افزودن فیلتر باعث کاهش حاشیه فاز و نزدیک شدن سیستم به ناپایداری شده است.');
end

%% 4. شبیه‌سازی با فیلتر (برای دیدن Trade-off)
% اجرای مجدد شبیه‌سازی اما این بار سنسور فیلتر می‌شود
y_filt_sim = zeros(size(t));
sensor_filtered = 0; % مقدار فیلتر شده

for i = 2:length(t)
    raw_sensor = y_filt_sim(i-1) + noise(i);
    
    % اعمال فیلتر پایین‌گذر روی سنسور
    % معادله تفاضلی فیلتر: val_f(i) = val_f(i-1) + dt*a*(raw - val_f(i-1))
    sensor_filtered = sensor_filtered + dt*a*(raw_sensor - sensor_filtered);
    
    error = ref(i) - sensor_filtered; % کنترلر حالا سیگنال تمیز را می‌بیند
    
    % PID Calculation
    % (Resetting integral for comparison fairness in simple code)
    if i==2; integral_error=0; prev_error=0; end 
    integral_error = integral_error + error * dt;
    derivative_error = (error - prev_error) / dt;
    control_signal = Kp*error + Ki*integral_error + Kd*derivative_error;
    
    plant_input = control_signal + disturbance(i);
    y_filt_sim(i) = y_filt_sim(i-1) + (dt/5) * (plant_input - y_filt_sim(i-1));
    prev_error = error;
end

figure(3);
plot(t, y, 'b', 'LineWidth', 1); hold on;
plot(t, y_filt_sim, 'r', 'LineWidth', 1.5);
legend('No Filter (Noisy)', 'With Filter (Smoother but maybe slower/oscillatory)');
title('Comparison: Effect of Filter on Output');
grid on;
