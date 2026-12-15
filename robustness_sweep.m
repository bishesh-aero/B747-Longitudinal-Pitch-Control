%% Multi-Condition Robustness Analysis (All 5 Boeing 747-100 Flight Conditions)
clear; clc; close all;

g   = 9.81;
Xde = 0.0;

% Published Boeing 747-100 longitudinal derivatives (SI units: m, s, kg, rad)
% Columns: Name, u0, Xu, Xw, Zu, Zw, Mu, Mw, Mq, Mw_dot, Zde, Mde
conds = {
    'Cond 5 (M0.50, 6.1km)',   158.02, -0.00718,  0.02867, -0.12019, -0.43002,  0.000296, -0.005603, -0.42107, -0.000431, -5.137, -1.1048;
    'Roskam (M0.65, 6.1km)',   205.13, -0.00652,  0.02408, -0.11103, -0.52489,  0.000083, -0.006351, -0.54169, -0.000515, -7.786, -1.6937;
    'Cond 7 (M0.80, 6.1km)',   252.84, -0.00602,  0.02659, -0.09000, -0.62201, -0.000726, -0.004921, -0.66721, -0.000695, -9.974, -2.0966;
    'Cond 9 (M0.80, 12.2km)*', 236.06, -0.00664,  0.01486, -0.09381, -0.31364,  0.000449, -0.003496, -0.33797, -0.000382, -5.477, -1.1586;
    'Cond 10 (M0.90, 12.2km)', 265.57, -0.02139, -0.00043, -0.05631, -0.39907, -0.000391, -0.006142, -0.39765, -0.000526, -5.666, -1.2135
    };

build_AB = @(r) deal( ...
    [r{3}, r{4}, 0, -g; ...
    r{5}, r{6}, r{2}, 0; ...
    r{7}+r{10}*r{5}, r{8}+r{10}*r{6}, r{9}+r{10}*r{2}, 0; ...
    0, 0, 1, 0], ...
    [Xde; r{11}; r{12}+r{10}*r{11}; 0] );

% 1. Compute Fixed Nominal Gains at Condition 4 (Nelson Condition 9)
[A_nom, B_nom] = build_AB(conds(4,:));
C_siso = [0 0 0 1];

% Fixed 2-DOF PID Gains
Kp = 3.2; Ki = 1.6; Kd = 2.6; Tf = 0.05; b = 0.65;
s  = tf('s');
C_ff = b*Kp + Ki/s;
C_fb = Kp + Ki/s + (Kd*s)/(Tf*s + 1);

% Fixed LQI Gains (matching Simulink Workspace tuning)
A_aug_nom = [A_nom, zeros(4,1); -C_siso, 0];
B_aug_nom = [B_nom; 0];
Q_aug     = diag([0, 0.01, 8.0, 25.0, 45.0]);
R         = 0.05;
K_aug     = lqr(A_aug_nom, B_aug_nom, Q_aug, R);

% 2. Evaluate Across All 5 Flight Conditions (+5 deg Step)
theta_ref_deg = 5;
theta_ref_rad = deg2rad(theta_ref_deg);
t = 0:0.01:15;

fprintf('==================== ROBUSTNESS SWEEP (FIXED NOMINAL GAINS) ====================\n');
fprintf('Flight Condition         | Ctrl |  Tr (s) | Mp (%%) |  Ts (s) | ess (%%) | |de|max\n');
fprintf('--------------------------------------------------------------------------------\n');

figure('Name', '5-Condition Robustness Sweep: PID vs LQI', 'NumberTitle', 'off');

for k = 1:5
    [A_k, B_k] = build_AB(conds(k,:));

    % --- 2-DOF PID Closed-Loop ---
    G_k   = -tf(ss(A_k, B_k, C_siso, 0));
    T_pid = minreal(C_ff * feedback(G_k, C_fb));
    U_pid = minreal(C_ff * feedback(1, C_fb * G_k));

    [y_pid, ~] = step(T_pid * theta_ref_rad, t);
    [u_pid, ~] = step(U_pid * theta_ref_rad, t);
    th_pid = rad2deg(y_pid);
    de_pid = -rad2deg(u_pid);

    inf_p  = stepinfo(th_pid, t, theta_ref_deg);
    ess_p  = abs(theta_ref_deg - th_pid(end)) / theta_ref_deg * 100;
    dmax_p = max(abs(de_pid));

    % --- LQI Closed-Loop ---
    A_aug_k = [A_k, zeros(4,1); -C_siso, 0];
    B_aug_k = [B_k; 0];
    sys_lqi = ss(A_aug_k - B_aug_k * K_aug, [zeros(4,1); 1], eye(5), zeros(5,1));

    [x_lqi, ~] = step(sys_lqi * theta_ref_rad, t);
    th_lqi = rad2deg(x_lqi(:,4));
    de_lqi = rad2deg(-(x_lqi * K_aug'));

    inf_l  = stepinfo(th_lqi, t, theta_ref_deg);
    ess_l  = abs(theta_ref_deg - th_lqi(end)) / theta_ref_deg * 100;
    dmax_l = max(abs(de_lqi));

    fprintf('%-24s | PID  |  %6.2f | %6.2f |  %6.2f |  %6.2f | %5.2f deg\n', ...
        conds{k,1}, inf_p.RiseTime, inf_p.Overshoot, inf_p.SettlingTime, ess_p, dmax_p);
    fprintf('%-24s | LQI  |  %6.2f | %6.2f |  %6.2f |  %6.2f | %5.2f deg\n', ...
        '', inf_l.RiseTime, inf_l.Overshoot, inf_l.SettlingTime, ess_l, dmax_l);
    fprintf('--------------------------------------------------------------------------------\n');

    subplot(2,2,1); plot(t, th_pid, 'LineWidth', 1.4); hold on;
    subplot(2,2,2); plot(t, th_lqi, 'LineWidth', 1.4); hold on;
    subplot(2,2,3); plot(t, de_pid, 'LineWidth', 1.4); hold on;
    subplot(2,2,4); plot(t, de_lqi, 'LineWidth', 1.4); hold on;
end

labels = {'Cond 5 (M0.50)', 'Roskam (M0.65)', 'Cond 7 (M0.80 Low)', 'Cond 9 (Nominal)*', 'Cond 10 (M0.90)'};
subplot(2,2,1); yline(5,'k:'); grid on; ylabel('\theta (deg)'); title('2-DOF PID Pitch Response'); legend(labels, 'Location', 'SouthEast');
subplot(2,2,2); yline(5,'k:'); grid on; ylabel('\theta (deg)'); title('LQI Pitch Response');
subplot(2,2,3); yline(-20,'r:'); grid on; xlabel('Time (s)'); ylabel('\delta_e (deg)'); title('2-DOF PID Elevator');
subplot(2,2,4); yline(-20,'r:'); grid on; xlabel('Time (s)'); ylabel('\delta_e (deg)'); title('LQI Elevator');