data = readtable('U:\Carriage 35Kg Data\Fwd and Rev Motion Profile Responses\Right Motor\Fwd and Rev Motion Profile Responses(Right)');
time = data.Time_100ms_interval*0.1;
pwm = data.PWM;
rpm = data.Right_Motor_RPM;
Ts = 0.1;
data_sys = iddata(rpm, pwm, Ts);
sys_tf = tfest(data_sys, 1, 0);
figure;
compare(data_sys, sys_tf);
data_val = readtable('U:\Carriage 35Kg Data\Fwd and Rev Motion Profile Responses\Validation data(Fwd-rev)\Fwd and Rev Motion Profile Responses(Right)');
time_val = data_val.Time_100ms_interval * 0.1;
pwm_val = data_val.PWM;
rpm_val = data_val.Right_Motor_RPM;
data_sys_val = iddata(rpm_val, pwm_val, Ts);
compare(data_sys_val, sys_tf);
[num, den] = tfdata(sys_tf, 'v');

