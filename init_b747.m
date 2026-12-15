%% ========================================================================
%  INIT_B747.M - Boeing 747-100 Longitudinal Flight Dynamics Initialization
% =========================================================================
% Project : Longitudinal Flight Dynamics and Pitch Controller Model in
%           MATLAB and Simulink (Boeing 747-100)
% Units   : Strict SI units (m, s, kg, rad), g = 9.81 m/s^2
%           (Convert theta, alpha = w/u0, and delta_e to deg only when plotting)
%
% USAGE:
%   1) Default benchmark (Nelson Condition 9):
%        init_b747
%   2) Select a specific flight condition before running:
%        flight_condition = 'Nelson5';   init_b747
%        flight_condition = 'Roskam';    init_b747
%        flight_condition = 'Nelson7';   init_b747
%        flight_condition = 'Nelson9';   init_b747   % Default
%        flight_condition = 'Nelson10';  init_b747
%
% STATE-SPACE MODEL:
%   State vector : x = [u; w; q; theta]   [m/s, m/s, rad/s, rad]
%   Input        : delta_e                [rad, positive trailing-edge down]
%   SISO output  : y_siso = theta         (PID / transfer function design)
%   Full output  : y_full = [u; w; q; theta] (LQR / Simulink plotting)
% =========================================================================

%% 1. Flight Condition Selector (Defaults to Nelson Condition 9)
if ~exist('flight_condition', 'var') || isempty(flight_condition)
flight_condition = 'Nelson9';
end

%% 2. Constant Aircraft & Environmental Parameters (SI Units)
g         = 9.81;         % Gravitational acceleration [m/s^2]
m         = 288774;       % Aircraft mass [kg]
Iyy       = 44878000;     % Pitch moment of inertia [kg-m^2]
theta_0   = 0.0;          % Steady level cruise trim pitch angle [rad]
X_delta_e = 0.0;          % Elevator longitudinal force derivative [m/(s^2-rad)]

%% 3. Flight Condition Selection Switch Block
fc_key = lower(strtrim(string(flight_condition)));

switch fc_key
case {"nelson5", "nelson 5", "fc5", "5"}
% 1. Nelson Condition 5: Mach 0.50, Low-Altitude Cruise
fc_name   = 'Nelson Condition 5 (Mach 0.50, Low-Altitude Cruise)';
h         = 6096;         % Altitude [m]
Mach      = 0.50;         % Cruise Mach number [-]
u0        = 158.02;       % Trim cruise airspeed [m/s]

    % Longitudinal stability derivatives
    Xu        = -0.00718;     % [1/s]
    Xw        =  0.02867;     % [1/s]
    Zu        = -0.12019;     % [1/s]
    Zw        = -0.43002;     % [1/s]
    Mu        =  0.000296;    % [1/(m-s)]
    Mw        = -0.005603;    % [1/(m-s)]
    Mq        = -0.42107;     % [1/s]
    Mw_dot    = -0.000431;    % [1/m]

    % Elevator control derivatives
    Z_delta_e = -5.137;       % [m/(s^2-rad)]
    M_delta_e = -1.1048;      % [1/(s^2-rad)]

case {"roskam", "roskam cruise", "roskam_cruise", "mach0.65", "2"}
    % 2. Roskam Cruise: Mach 0.65, Mid-Speed Low-Altitude Cruise
    fc_name   = 'Roskam Cruise (Mach 0.65, Mid-Speed Low-Altitude Cruise)';
    h         = 6096;         % Altitude [m]
    Mach      = 0.65;         % Cruise Mach number [-]
    u0        = 205.13;       % Trim cruise airspeed [m/s]

    % Longitudinal stability derivatives
    Xu        = -0.00652;     % Total Xu [1/s] (aerodynamic-only: -0.00596 1/s)
    Xw        =  0.02408;     % [1/s]
    Zu        = -0.11103;     % [1/s]
    Zw        = -0.52489;     % [1/s]
    Mu        =  0.000083;    % [1/(m-s)]
    Mw        = -0.006351;    % [1/(m-s)]
    Mq        = -0.54169;     % [1/s]
    Mw_dot    = -0.000515;    % [1/m]

    % Elevator control derivatives
    Z_delta_e = -7.786;       % [m/(s^2-rad)]
    M_delta_e = -1.6937;      % [1/(s^2-rad)]

case {"nelson7", "nelson 7", "fc7", "7"}
    % 3. Nelson Condition 7: Mach 0.80, High-Speed Low-Altitude Cruise
    fc_name   = 'Nelson Condition 7 (Mach 0.80, High-Speed Low-Altitude Cruise)';
    h         = 6096;         % Altitude [m]
    Mach      = 0.80;         % Cruise Mach number [-]
    u0        = 252.84;       % Trim cruise airspeed [m/s]

    % Longitudinal stability derivatives
    Xu        = -0.00602;     % [1/s]
    Xw        =  0.02659;     % [1/s]
    Zu        = -0.09000;     % [1/s]
    Zw        = -0.62201;     % [1/s]
    Mu        = -0.000726;    % [1/(m-s)]
    Mw        = -0.004921;    % [1/(m-s)]
    Mq        = -0.66721;     % [1/s]
    Mw_dot    = -0.000695;    % [1/m]

    % Elevator control derivatives
    Z_delta_e = -9.974;       % [m/(s^2-rad)]
    M_delta_e = -2.0966;      % [1/(s^2-rad)]

case {"nelson9", "nelson 9", "fc9", "9", "default"}
    % 4. Nelson Condition 9: Mach 0.80, Standard High-Altitude Cruise (DEFAULT)
    fc_name   = 'Nelson Condition 9 (Mach 0.80, Standard High-Altitude Cruise - DEFAULT)';
    h         = 12192;        % Altitude [m]
    Mach      = 0.80;         % Cruise Mach number [-]
    u0        = 236.06;       % Trim cruise airspeed [m/s]

    % Longitudinal stability derivatives
    Xu        = -0.00664;     % [1/s]
    Xw        =  0.01486;     % [1/s]
    Zu        = -0.09381;     % [1/s]
    Zw        = -0.31364;     % [1/s]
    Mu        =  0.000449;    % [1/(m-s)]
    Mw        = -0.003496;    % [1/(m-s)]
    Mq        = -0.33797;     % [1/s]
    Mw_dot    = -0.000382;    % [1/m]

    % Elevator control derivatives
    Z_delta_e = -5.477;       % [m/(s^2-rad)]
    M_delta_e = -1.1586;      % [1/(s^2-rad)]

case {"nelson10", "nelson 10", "fc10", "10"}
    % 5. Nelson Condition 10: Mach 0.90, High-Speed Transonic Cruise
    % Note: Transonic compressibility causes a sharp drag rise in Xu
    %       and a slightly negative Xw.
    fc_name   = 'Nelson Condition 10 (Mach 0.90, High-Speed Transonic Cruise)';
    h         = 12192;        % Altitude [m]
    Mach      = 0.90;         % Cruise Mach number [-]
    u0        = 265.57;       % Trim cruise airspeed [m/s]

    % Longitudinal stability derivatives
    Xu        = -0.02139;     % [1/s]
    Xw        = -0.00043;     % [1/s]
    Zu        = -0.05631;     % [1/s]
    Zw        = -0.39907;     % [1/s]
    Mu        = -0.000391;    % [1/(m-s)]
    Mw        = -0.006142;    % [1/(m-s)]
    Mq        = -0.39765;     % [1/s]
    Mw_dot    = -0.000526;    % [1/m]

    % Elevator control derivatives
    Z_delta_e = -5.666;       % [m/(s^2-rad)]
    M_delta_e = -1.2135;      % [1/(s^2-rad)]

otherwise
    error('init_b747:InvalidFlightCondition', ...
        ['Unknown flight_condition "%s". Valid options are: ', ...
         '''Nelson5'', ''Roskam'', ''Nelson7'', ''Nelson9'' (default), ''Nelson10''.'], ...
        string(flight_condition));


end

%% 4. Linearized Longitudinal State-Space Matrices
% State vector: x = [u; w; q; theta], Input: delta_e [rad]
A = [ Xu,                  Xw,                  0,              -g;
Zu,                  Zw,                  u0,              0;
Mu + Mw_dot * Zu,    Mw + Mw_dot * Zw,    Mq + Mw_dot*u0,  0;
0,                   0,                   1,               0 ];

B = [ X_delta_e;
Z_delta_e;
M_delta_e + Mw_dot * Z_delta_e;
0 ];

% SISO output (pitch angle theta) for transfer function & PID controller design
C_siso = [0, 0, 0, 1];
D_siso = 0;

% Full-state output for LQR design and Simulink plotting (alpha = w / u0)
C_full = eye(4);
D_full = zeros(4, 1);

% Default C and D aliases (set to full-state for Simulink State-Space block)
C = C_full;
D = D_full;

%% 5. Control System Toolbox Models (if available)
if exist('ss', 'file') == 2
sys_siso = ss(A, B, C_siso, D_siso, ...
'StateName',  {'u', 'w', 'q', 'theta'}, ...
'InputName',  {'delta_e'}, ...
'OutputName', {'theta'});

sys_full = ss(A, B, C_full, D_full, ...
    'StateName',  {'u', 'w', 'q', 'theta'}, ...
    'InputName',  {'delta_e'}, ...
    'OutputName', {'u', 'w', 'q', 'theta'});

G_theta_de = tf(sys_siso);   % Open-loop pitch-angle transfer function theta(s)/delta_e(s)


else
sys_siso   = [];
sys_full   = [];
G_theta_de = [];
warning('init_b747:NoCST', ...
'Control System Toolbox not found. Raw matrices (A, B, C_siso, C_full) are available.');
end

%% 6. Controller Design Targets & Actuator Limits (SI Units)
specs.rise_time_max_s      = 2.0;              % Rise time < 2 s
specs.overshoot_max_pct    = 10.0;             % Overshoot < 10%
specs.settling_time_max_s  = 10.0;             % Settling time < 5-10 s
specs.ss_error_max_pct     = 2.0;              % Steady-state error < 2%
specs.delta_e_limit_rad    = deg2rad(25.0);    % Elevator saturation limit [rad] (+/- 20 to 25 deg)
specs.delta_e_limit_deg    = 25.0;             % Reference limit for plotting [deg]

%% 7. Open-Loop Modal Analysis (Short Period & Phugoid)
eigs_ol = eig(A);
[~, sort_idx] = sort(abs(eigs_ol), 'descend');
eigs_ol = eigs_ol(sort_idx);

sp_eigs = eigs_ol(1:2);
ph_eigs = eigs_ol(3:4);

wn_sp   = abs(sp_eigs(1));
zeta_sp = -real(sp_eigs(1)) / wn_sp;

wn_ph   = abs(ph_eigs(1));
zeta_ph = -real(ph_eigs(1)) / wn_ph;

%% 8. Console Summary
fprintf('\n====================================================================\n');
fprintf(' Boeing 747-100 Initialized: %s\n', fc_name);
fprintf('\n');
fprintf(' Altitude       : %8.1f m   | Mach : %.2f | u0 : %.2f m/s\n', h, Mach, u0);
fprintf(' Mass           : %8.0f kg  | Iyy  : %.3e kg-m^2\n', m, Iyy);
fprintf(' Short Period   : wn = %.4f rad/s, zeta = %.4f\n', wn_sp, zeta_sp);
fprintf(' Phugoid        : wn = %.4f rad/s, zeta = %.4f\n', wn_ph, zeta_ph);
fprintf('\n\n');