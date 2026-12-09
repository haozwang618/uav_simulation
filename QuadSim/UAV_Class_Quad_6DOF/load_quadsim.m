% load_quadsim.m
%
% Initializer for quadsim.mdl.
%
% Developed for JHU EP 525.461, UAV Systems & Control
% Adapted from design project in "Small Unmanned Aircraft: Theory and
% Practice", RWBeard & TWMcClain, Princeton Univ. Press, 2012

% Bring up simulink model
open('quadsim')

% Load quadcopter UAV parameters
P = init_quadsim_params;

% Compute the trim condition and set trim parameters in P
P.delta_t0 =sqrt(P.mass * P.gravity/ (4*P.rho *P.C_prop *P.S_prop*P.k_motor*P.k_motor));

%P.wind_n = -1;            % m/s
%P.wind_e =  3;            % m/s
%P.prop_1_omega_bias = -5; % rad/s
%P.prop_2_omega_bias =  5; % rad/s
%P.prop_3_omega_bias = -2; % rad/s 
%P.prop_4_omega_bias = 10; % rad/s

%altitude gains
P.alt_kp =0.25/5;
P.alt_ki = 0.005;
P.alt_kd = 0.06;
% pitch gains
P.pitch_kp =0.01/deg2rad(5);
P.pitch_ki = 0.06;
P.pitch_kd = 0.0175;
% roll gains
P.roll_kp =0.01/deg2rad(5);
P.roll_ki = 0.06;
P.roll_kd = 0.0175;
% yaw gains
P.yaw_kp =0.01/deg2rad(5);
P.yaw_ki = 0.01;
P.yaw_kd = 0.09;

%horizontal velocity gains
P.hx_kp = deg2rad(-10)/5;
P.hx_ki = -0.04;

P.hy_kp = deg2rad(10)/5;
P.hy_ki = 0.04;

%speed gain
P.k_pos = 0.8;