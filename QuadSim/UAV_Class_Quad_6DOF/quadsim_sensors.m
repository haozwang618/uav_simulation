% quadsim_sensors.m
%
% Generation of sensor measurements for quadsim
%
% Inputs:
%   Forces and Moments (used to create accelerometer measurement)
%   UAV States
%   Wind vector
%   Time
%
% Outputs:
%   Sensor Measurements
%
% Developed for JHU EP 525.461, UAV Systems & Control
% Adapted from design project in "Small Unmanned Aircraft: Theory and
% Practice", RWBeard & TWMcClain, Princeton Univ. Press, 2012
%   
function out = quadsim_sensors(uu, P)

    % Extract variables from input vector uu
    %   uu = [f_and_m(1:6); x(1:12); wind_ned(1:3); time(1)];
    k=(1:6);           f_and_m=uu(k);   % Forces and Moments, body
    k=k(end)+(1:12);   x=uu(k);         % states
    k=k(end)+(1:3);    wind_ned=uu(k);  % wind vector, ned, m/s
    k=k(end)+(1);      time=uu(k);      % Simulation time, s

    % Extract forces and moments from f_and_m
    fb_x = f_and_m(1); % Total force along body x, N
    fb_y = f_and_m(2); % Total force along body y, N
    fb_z = f_and_m(3); % Total force along body z, N
    mb_x = f_and_m(4); % Total moment about body x, N-m
    mb_y = f_and_m(5); % Total moment about body y, N-m
    mb_z = f_and_m(6); % Total moment about body z, N-m

    % Extract state variables from x
    pn    = x(1);   % North position, m
    pe    = x(2);   % East position, m
    pd    = x(3);   % Down position, m
    u     = x(4);   % body-x groundspeed component, m/s
    v     = x(5);   % body-y groundspeed component, m/s
    w     = x(6);   % body-z groundspeed component, m/s
    phi   = x(7);   % EulerAngle: roll, rad
    theta = x(8);   % EulerAngle: pitch, rad
    psi   = x(9);   % EulerAngle: yaw, rad
    p     = x(10);  % body rate about x, rad/s
    q     = x(11);  % body rate about y, rad/s
    r     = x(12);  % body rate about z, rad/s

    persistent time_gps_prev ...
               gps_north_error gps_east_error gps_alt_error ...
               pn_gps pe_gps alt_gps Vn_gps Ve_gps Vd_gps
    if(time==0)
        gps_north_error = P.sigma_bias_gps_north *randn;
        gps_east_error = P.sigma_bias_gps_east *randn;
        gps_alt_error = P.sigma_bias_gps_alt * randn;
        time_gps_prev = -inf; % Force update at time==0
    end
    if(time>time_gps_prev+P.Ts_gps)
         % Gauss-Markov growth of GPS position errors
        
        gps_north_error = exp(-P.Ts_gps/P.tau_gps)*gps_north_error + P.sigma_eta_gps_north * randn *sqrt(P.Ts_gps);
        gps_east_error  = exp(-P.Ts_gps/P.tau_gps)*gps_east_error + P.sigma_eta_gps_east* randn *sqrt(P.Ts_gps);
        gps_alt_error   = exp(-P.Ts_gps/P.tau_gps)*gps_alt_error + P.sigma_eta_gps_alt* randn *sqrt(P.Ts_gps);

        % GPS Position Measurements
            pn_gps= pn + gps_north_error;
            pe_gps= pe + gps_east_error;
            alt_gps=-pd + gps_alt_error;

            % GPS Velocity Measurements
        R_ned2b = eulerToRotationMatrix(phi,theta,psi);
        R_b2ned = R_ned2b';
        v_ned = R_b2ned *[u;v;w];
        Vn_gps= v_ned(1) + P.sigma_noise_gps_speed*randn;
        Ve_gps= v_ned(2) + P.sigma_noise_gps_speed*randn;
        Vd_gps= v_ned(3) + P.sigma_noise_gps_speed*randn;

        time_gps_prev = time;
    end
            p_gyro=p + P.sigma_noise_gyro * randn;
            q_gyro=q + P.sigma_noise_gyro * randn;
            r_gyro=r + P.sigma_noise_gyro * randn;
            ax_accel=fb_x/P.mass + P.gravity*sin(theta) + P.sigma_noise_accel * randn;
            ay_accel=fb_y/P.mass - P.gravity*cos(theta)*sin(phi) + P.sigma_noise_accel * randn;
            az_accel=fb_z/P.mass - P.gravity*cos(theta)*cos(phi) + P.sigma_noise_accel * randn;
            static_press=0;
            diff_press=0;

            % Magnetometer Measurement
    persistent bias_mag
    if(time==0)
        bias_mag = P.sigma_bias_mag*randn;
    end
            psi_mag=psi + bias_mag + P.sigma_noise_mag*randn;

    % Compile output vector
    out = [ ...
            pn_gps; ...
            pe_gps; ...
            alt_gps;  ...
            Vn_gps; ...
            Ve_gps; ...
            Vd_gps; ...
            p_gyro; ...
            q_gyro; ...
            r_gyro; ...
            ax_accel;...
            ay_accel;...
            az_accel;...
            static_press; ...
            diff_press; ...
            psi_mag;...        
            0; % future use
            0; % future use
            0; % future use
          ]; % Length: 18

end