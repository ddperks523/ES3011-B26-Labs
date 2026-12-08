%% 
% This script is written for Lab 6 of ES3011 B26 by 
% Aditi Bhattamishra, Kate Stahler, and Yael Whitson (Team 13).
% The script is adapted using a demo script previously provided. 
% Due 12/9/2026

clear; clc;

% Used for finding the ramp response using the step response
s = tf('s');

%% Mass-Spring-Damper System (Q1)

% Create system properties and constants variables
m = 1; %mass [Kg]
k = 10; %spring constant [N/m]
b = 20; %damping constant [N*s/m]
F = 2; %input force [N]

% Create time array
T = 2; %simulation time [s]
dt = 0.01; %time step [s]
t = 0:dt:T; %time array [t]

% Initialize PID
Kp = 350;
Ki = 300;
Kd = 50;
P = pid(Kp); %P controller only
PiD = pid(Kp, Ki, Kd); %PID controller

%Create open-loop transfer function
num = 1; %numerator
denom = [m b k]; %denominator
OL = tf(num, denom); %transfer function

%create closed-loop unity feedback model
CLP = feedback(OL*P, 1); %P controller only
CLPID = feedback(OL*PiD, 1); %PID controller

% Create figure, start with first subplot of open-loop step response
figure;
tiledlayout(2,1);

nexttile;
stepplot(F*OL, 'b', 'LineWidth', 1.5);
title("Mass-Spring-Damper System: Open-Loop Step Response");
xlabel("Time (s)");
ylabel("Amplitude y(t)");

transient = stepinfo(OL*F, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]);

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties (extracted from stepinfo)"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;

% Create figure of P-controller closed-loop response
figure;
tiledlayout(2,1);

nexttile;
stepplot(CLP, t, 'b', 'LineWidth', 1.5);
title("Mass-Spring-Damper System: Closed-Loop Response w/ P-Controller");
xlabel("Time (s)");
ylabel("Amplitude y(t)");

%Gather transient response data
transient = stepinfo(CLP*F, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]);

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties (extracted from stepinfo)"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;

% Create figure of PID-controller closed-loop response
figure;
tiledlayout(2,1);

nexttile;
stepplot(CLPID, t, 'b', 'LineWidth', 1.5);
title("Mass-Spring-Damper System: Closed-Loop Response w/ PID-Controller");
xlabel("Time (s)");
ylabel("Amplitude y(t)");

%Gather transient response data
transient = stepinfo(CLPID*F, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]);

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties (extracted from stepinfo)"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;

%% Cruise-Control Car (Q2)

% Create system properties and constants variables
m = 1500; %vehicle mass [kg]
b = 50; %damping coefficient [N*s/m]
r = 10; %reference speed [m/s]

% Create time array
T = 200; %simulation time [s]
dt = 0.1; %time step [s]
t = 0:dt:T; %time array [t]

% Initialize P
KpA = pid(1);
KpB = pid(10);
KpC = pid(50);

% Create transfer function
num = 1; %numerator
denom = [m b]; %denominator
OL = tf(num, denom); %create transfer function scaled for input

%create closed-loop unity feedback model
CLPA = feedback(OL*KpA, 1); %P=1
CLPB = feedback(OL*KpB, 1); %P=10
CLPC = feedback(OL*KpC, 1); %P=50

% Create figure with all three Kp values + transient response info for each
% Kp value
figure;
tiledlayout(2,2);

nexttile;
hold on;
stepplot(CLPA*r, t, 'b', 'LineWidth', 1.5); %plot ramp response
stepplot(CLPB*r, t, 'g', 'LineWidth', 1.5); %plot ramp response
stepplot(CLPC*r, t, 'r', 'LineWidth', 1.5); %plot ramp response
title("Car Cruise-Control: Step-Responses with Varied K_p Values");
xlabel("Time (s)");
ylabel("Amplitude y(t)");
legend("K_p = 1", "K_p = 10", "K_p = 50");
grid on;
hold off;

%Gather transient response data
transient = stepinfo(CLPA*r, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]); %collect transient response info

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties For K_p = 1"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;


%Gather transient response data
transient = stepinfo(CLPB*r, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]); %collect transient response info

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties For K_p = 10"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;

%Gather transient response data
transient = stepinfo(CLPC*r, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]); %collect transient response info

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties For K_p = 50"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;

tunerMax = pid(250, 100, 150); %start with maximum bounds for each coeff
pidTuner(OL, tunerMax);

tuned = pid(238.3977, 18.4611, 0);
CLtuned = feedback(OL*tuned, 1);
CLtunedMax = feedback(OL*tunerMax, 1);

figure;
tiledlayout(2,1);

nexttile;
hold on;
stepplot(CLtuned*r, t, 'b', 'LineWidth', 1.5); 
stepplot(CLtunedMax*r, t, 'g', 'LineWidth', 1.5); 
title("Car Cruise-Control: Step-Responses with Max Allowed vs Optimal Tuning PID Coefficients");
xlabel("Time (s)");
ylabel("Amplitude y(t)");
legend("Tuned Coefficients", "Max Coefficients");
grid on;
hold off;

%Gather transient response data
transientTuned = stepinfo(CLtuned*r, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]); %collect transient response info
transientMax = stepinfo(CLtunedMax*r, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]); %collect transient response info

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties For Max PID Coefficients"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transientMax.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transientMax.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transientMax.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transientMax.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transientMax.Overshoot)+newline ...
    +"Step Response Transient Properties For Tuned"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transientTuned.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transientTuned.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transientTuned.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transientTuned.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transientTuned.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;


%% Motor Position (Q3)

% Create system properties and constants variables
J = 3.23*10^(-6); %rotor moment of inertia [kg*m^2]
b = 3.51*10^(-6); %motor friction coefficient [N*s/m]
K = 0.0275; %electric force/motor torque coefficient [V/rad/sec]
R = 4; %resistance [Ohm]
L = 2.75*10^(-6); %inductance [H]
V = 100; %reference voltage [V]

% Create time array
T = 0.25; %simulation time [s]
dt = 0.001; %time step [s]
t = 0:dt:T; %time array [t]

% Initialize P
KpA = pid(1);
KpB = pid(10);
KpC = pid(50);

% Create transfer function
num = k; %numerator
denom = [J*L (J*R+L*b) (R*b + K^2) 0]; %denominator
OL = tf(num, denom); %create transfer function scaled for input

%create closed-loop unity feedback model
CLPA = feedback(OL*KpA, 1); %P=1
CLPB = feedback(OL*KpB, 1); %P=10
CLPC = feedback(OL*KpC, 1); %P=50

%Gather transient response data
transient = stepinfo(OL*V, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]); %collect transient response info

% Create figure with all three plots 
figure;
tiledlayout(2,1);

nexttile;
stepplot(OL*V, 'b', 'LineWidth', 1.5); %plot step response 
hold on;
plot(transient.PeakTime, transient.Peak, 'Marker', 'square', 'MarkerFaceColor', 'r', 'MarkerSize', 8, 'Color', 'r'); %plot peak time + peak value which is final value + overshoot
xline(transient.RiseTime, "Color", 'g', 'LineStyle', '--', 'LineWidth', 1.5); %plot rise time as a vertical line
xline(transient.SettlingTime, "Color", 'm', 'LineStyle', '--', 'LineWidth', 1.5); %plot settling time as a vertical line
title("Motor Position: Step Response w/ V=100V and Transient Variables Shown");
xlabel("Time (s)");
ylabel("Amplitude y(t)");
legend("Step Response", "Peak Point at Peak Time tP", "Rise Time tR", "Settling Time tS", 'Location', 'southeast');

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties (extracted from stepinfo)"+newline... 
                  +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
                  +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
                  +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
                  +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
                  +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;

% Create figure with all three Kp values + transient response info for each
% Kp value
figure;
tiledlayout(2,2);

nexttile;
hold on;
stepplot(CLPA*V, t, 'b', 'LineWidth', 1.5); %plot ramp response
stepplot(CLPB*V, t, 'g', 'LineWidth', 1.5); %plot ramp response
stepplot(CLPC*V, t, 'r', 'LineWidth', 1.5); %plot ramp response
title("Motor Position: Step-Responses with Varied K_p Values");
xlabel("Time (s)");
ylabel("Amplitude y(t)");
legend("K_p = 1", "K_p = 10", "K_p = 50");
grid on;
hold off;

%Gather transient response data
transient = stepinfo(CLPA*V, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]); %collect transient response info

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties For K_p = 1"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;


%Gather transient response data
transient = stepinfo(CLPB*V, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]); %collect transient response info

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties For K_p = 10"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;

%Gather transient response data
transient = stepinfo(CLPC*V, 'SettlingTimeThreshold', 0.02, 'RiseTimeLimits', [0 1]); %collect transient response info

nexttile;
axis([0 5 0 5]);
axis off;
transientProps = "Step Response Transient Properties For K_p = 50"+newline... 
    +"2% Settling Time t_s (seconds): "+num2str(transient.SettlingTime)+newline...
    +"Rise Time t_r (seconds): " + num2str(transient.RiseTime)+newline...
    +"Peak Time t_p (seconds): " + num2str(transient.PeakTime)+newline...
    +"Peak Value y(t_p): " + num2str(transient.Peak)+newline...
    +"Max Overshoot M_p (%): " +num2str(transient.Overshoot);
text(1, 2, transientProps, ...
    'BackgroundColor', [1 1 1], ...
    'EdgeColor', [0 0 0]);
grid on;
hold off;


%% This is variable definitions for the Simulink model of Q2
m = 1500;
b = 50;
u = 100;
Kp = 800;
Ki = 40;