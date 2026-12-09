% quadsim_control.m
%
% Flight control logic for quadsim
%
% Inputs:
%   Trajectory commands
%   State Feedbacks
%   Time
%
% Outputs:
%   Control surface commands
%   Autopilot state commands (for logging and plotting)
%
% Developed for JHU EP 525.461, UAV Systems & Control
% Adapted from design project in "Small Unmanned Aircraft: Theory and
% Practice", RWBeard & TWMcClain, Princeton Univ. Press, 2012
%   
function out = quadsim_control(uu,P)

    % Extract variables from input vector uu
    %   uu = [traj_cmds(1:4); estimates(1:23); time(1)];
    k=(1:4);         traj_cmds=uu(k); % Trajectory Commands
    k=k(end)+(1:23); estimates=uu(k); % Feedback state estimates
    k=k(end)+(1);    time=uu(k);      % Simulation time, s

    % Extract variables from traj_cmds
    h_c      = traj_cmds(1);  % commanded altitude (m)
    Vhorz_c  = traj_cmds(2);  % commanded horizontal speed (m/s) (change from uavsim)
    chi_c    = traj_cmds(3);  % commanded course (rad)
    psi_c    = traj_cmds(4);  % yaw course (rad) (change from uavsim)

    % Extract variables from estimates
    pn_hat       = estimates(1);  % inertial North position, m
    pe_hat       = estimates(2);  % inertial East position, m
    h_hat        = estimates(3);  % altitude, m
    Va_hat       = estimates(4);  % airspeed, m/s
    phi_hat      = estimates(5);  % roll angle, rad
    theta_hat    = estimates(6);  % pitch angle, rad
    psi_hat      = estimates(7);  % yaw angle, rad
    p_hat        = estimates(8);  % body frame roll rate, rad/s
    q_hat        = estimates(9);  % body frame pitch rate, rad/s
    r_hat        = estimates(10); % body frame yaw rate, rad/s
    Vn_hat       = estimates(11); % north speed, m/s
    Ve_hat       = estimates(12); % east speed, m/s
    Vd_hat       = estimates(13); % downward speed, m/s
    wn_hat       = estimates(14); % wind North, m/s
    we_hat       = estimates(15); % wind East, m/s    
    future_use   = estimates(16:23);

    % Initialize controls to trim (to be with PID logic)
    delta_e=P.delta_e0;
    delta_a=P.delta_a0;
    delta_r=P.delta_r0;
    delta_t=P.delta_t0;
    
    % Initialize autopilot commands (may be overwritten with PID logic)
    phi_c = 0;
    theta_c = 0;

    % Set "first-time" flag, which is used to initialize PID integrators
    firstTime=(time==0);

    % Flight control logic
    %   <code goes here>
    % e.g.
    %    delta_a = PID_roll_hold(phi_c, phi_hat, p_hat, firstTime, P);
    %
    % Note: For logging purposes, use variables: 
    %         Vhorz_c,  chi_c, h_c, phi_c, theta_c, psi_c
   % if time < 20
   %     h_c = 25;
   % else
   %     h_c = 70;
   % end  
    %delta_t = PIR_alt(h_c, h_hat, -Vd_hat, firstTime, P);
    %theta_c = deg2rad(-5);
    %if time < 50
    %    theta_c = deg2rad(5);
    %end
    %delta_e = PIR_pitch(theta_c, theta_hat, q_hat, firstTime, P);
    
    %phi_c = deg2rad(5);
    %delta_a = PIR_roll(phi_c, phi_hat, p_hat, firstTime, P);
    
    %psi_c = deg2rad(3);
    %delta_r = PIR_yaw(psi_c, psi_hat, r_hat, firstTime, P);

    %persistent deg
    %if(firstTime)
    %    deg=0;
    %end
    %deg = deg+ 1;
    %psi_c = wrapToPi(deg2rad(deg));

    [WP_n, WP_e, h_c, psi_c] = get_quadsim_trajectory_commands(time);
    
    %velocity command in inertial frame
    [Vn_c, Ve_c, chi_c, Vhorz_c] = PIR_position(WP_e,WP_n,pe_hat,pn_hat, P);
    %h_c = 100;
    
    %converter to body velocty
    if (h_c - h_hat <-10)
       h_c = h_hat-10;
    end
    VHx_c = Vn_c*cos(psi_hat) + Ve_c*sin(psi_hat) ;
    VHy_c = -Vn_c*sin(psi_hat) + Ve_c*cos(psi_hat);
    %VHx_c = 1;
    %VHy_c = 1;
    VHx = Vn_hat*cos(psi_hat) + Ve_hat*sin(psi_hat);
    VHy = -Vn_hat*sin(psi_hat) + Ve_hat*cos(psi_hat);

    theta_c = PIR_VHx(VHx_c, VHx, 0, firstTime, P);
    phi_c = PIR_VHy(VHy_c, VHy, 0, firstTime, P);
    %delta_t = P.delta_t0 + 0.01;
    %delta_e = 0.01; 
    %delta_a = 0.01;
    %delta_r = 0.01;
    delta_t = PIR_alt(h_c, h_hat, -Vd_hat, firstTime, P);
    %delta_t = PIR_alt(P.h0_m + 1, h_hat, -Vd_hat, firstTime, P);
    %delta_e = PIR_pitch(theta_c, theta_hat, q_hat, firstTime, P);
    %theta_c = deg2rad(1);
    delta_e = PIR_pitch(theta_c, theta_hat, q_hat, firstTime, P);
    delta_a = PIR_roll(phi_c, phi_hat, p_hat, firstTime, P);
    %phi_c = deg2rad(1);
    %delta_a = PIR_roll(phi_c, phi_hat, p_hat, firstTime, P);
    delta_r = PIR_yaw(psi_c, psi_hat, r_hat, firstTime, P);
    %psi_c = deg2rad(1);
    %delta_r = PIR_yaw(psi_c, psi_hat, r_hat, firstTime, P);
    
    % Compile vector of control surface deflections
    delta = [ ...
            delta_e; ...
            delta_a; ...
            delta_r; ...
            delta_t; ...
        ];

    % Override control delta with manual flight delta
    if P.manual_flight_flag
        error('Manual flight not supported in quadsim')
    end

    % Compile autopilot commands for logging/vis
    ap_command = [ ...
            Vhorz_c; ...
            h_c; ...
            chi_c; ...
            phi_c; ...
            theta_c; 
            psi_c; ... % change from uavsim
            0; ... % future use
            0; ... % future use
            0; ... % future use
        ];

    % Compile output vector
    out=[delta;ap_command]; % 4+9=13

end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Speed
%   - regulate position by returning speed
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [Vn_cd, Ve_cd, chi_c, speed] = PIR_position(Wp_east,Wp_north,p_est,p_north, P)
    kp = P.k_pos;
    u_upper_limit = 8.0;
    diff = [Wp_east - p_est; Wp_north - p_north];
    chi_c = atan2(diff(1), diff(2));
    speed = kp * norm(diff);

    if speed > u_upper_limit
        speed = u_upper_limit;
    end
    Vn_cd = speed *cos(chi_c);
    Ve_cd = speed *sin(chi_c);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% VHy
%   - regulate pitch for horizontal x
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function u = PIR_VHy(VHy_c, VHy, not_used, init_flag, P)

    % Set up PI with rate feedback
    y_c = VHy_c;   % Command
    y = VHy;   % Feedback
    kp = P.hy_kp;
    ki = P.hy_ki;
    
    u_lower_limit = -0.35;
    u_upper_limit = 0.35;

    % Initialize integrator (e.g. when t==0)
   
    persistent error_int;
    if( init_flag )   
        error_int = 0;
        
    end  

    % Perform "PI with rate feedback"
    error = y_c - y;  % Error between command and response
    error_int = error_int + P.Ts*error; % Update integrator
    
    u = kp*error + ki*error_int;

    % Output saturation & integrator clamping
    %   - Limit u to u_upper_limit & u_lower_limit
    %   - Clamp if error is driving u past limit
    if u > u_upper_limit
        u = u_upper_limit;
        if ki*error>0
            error_int = error_int - P.Ts*error;
        end
    elseif u < u_lower_limit
        u = u_lower_limit;
        if ki*error<0
            error_int = error_int - P.Ts*error;
        end
    end
    
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% VHx
%   - regulate pitch for horizontal x
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function u = PIR_VHx(VHx_c, VHx, not_used, init_flag, P)

    % Set up PI with rate feedback
    y_c = VHx_c;   % Command
    y = VHx;   % Feedback
    kp = P.hx_kp;
    ki = P.hx_ki;
    
    u_lower_limit = -0.35;
    u_upper_limit = 0.35;

    % Initialize integrator (e.g. when t==0)
   
    persistent error_int;
    if( init_flag )   
        error_int = 0;
        
    end  

    % Perform "PI with rate feedback"
    error = y_c - y;  % Error between command and response
    error_int = error_int + P.Ts*error; % Update integrator
    
    u = kp*error + ki*error_int;

    % Output saturation & integrator clamping
    %   - Limit u to u_upper_limit & u_lower_limit
    %   - Clamp if error is driving u past limit
    if u > u_upper_limit
        u = u_upper_limit;
        if ki*error>0
            error_int = error_int - P.Ts*error;
        end
    elseif u < u_lower_limit
        u = u_lower_limit;
        if ki*error<0
            error_int = error_int - P.Ts*error;
        end
    end
    
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Yaw
%   - regulate Yaw
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function u = PIR_yaw(psi_c, psi_hat, r_hat, init_flag, P)

    % Set up PI with rate feedback
    y_c = psi_c;   % Command
    y = psi_hat;   % Feedback
    kp = P.yaw_kp;
    ki = P.yaw_ki;
    kd = P.yaw_kd;
    y_dot = r_hat;
    u_lower_limit = -0.1;
    u_upper_limit = 0.1;

    % Initialize integrator (e.g. when t==0)
   
    persistent error_int;
    if( init_flag )   
        error_int = 0;
        
    end  

    % Perform "PI with rate feedback"
    error = y_c - y;  % Error between command and response
    error = wrapToPi(error);
    error_int = error_int + P.Ts*error; % Update integrator
    
    u = kp*error + ki*error_int - kd*y_dot ;

    % Output saturation & integrator clamping
    %   - Limit u to u_upper_limit & u_lower_limit
    %   - Clamp if error is driving u past limit
    if u > u_upper_limit
        u = u_upper_limit;
        if ki*error>0
            error_int = error_int - P.Ts*error;
        end
    elseif u < u_lower_limit
        u = u_lower_limit;
        if ki*error<0
            error_int = error_int - P.Ts*error;
        end
    end
    
end


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Roll
%   - regulate Roll
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function u = PIR_roll(phi_c, phi_hat, p_hat, init_flag, P)

    % Set up PI with rate feedback
    y_c = phi_c;   % Command
    y = phi_hat;   % Feedback
    kp = P.roll_kp;
    ki = P.roll_ki;
    kd = P.roll_kd;
    y_dot = p_hat;
    u_lower_limit = -0.35;
    u_upper_limit = 0.35;

    % Initialize integrator (e.g. when t==0)
   
    persistent error_int;
    if( init_flag )   
        error_int = 0;
        
    end  

    % Perform "PI with rate feedback"
    error = y_c - y;  % Error between command and response
    error_int = error_int + P.Ts*error; % Update integrator
    u = kp*error + ki*error_int - kd*y_dot ;

    % Output saturation & integrator clamping
    %   - Limit u to u_upper_limit & u_lower_limit
    %   - Clamp if error is driving u past limit
    if u > u_upper_limit
        u = u_upper_limit;
        if ki*error>0
            error_int = error_int - P.Ts*error;
        end
    elseif u < u_lower_limit
        u = u_lower_limit;
        if ki*error<0
            error_int = error_int - P.Ts*error;
        end
    end
    
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% pitch
%   - regulate pitch
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function u = PIR_pitch(theta_c, theta_hat, q_hat, init_flag, P)

    % Set up PI with rate feedback
    y_c = theta_c;   % Command
    y = theta_hat;   % Feedback
    kp = P.pitch_kp;
    ki = P.pitch_ki;
    kd = P.pitch_kd;
    y_dot = q_hat;
    u_lower_limit = -0.35;
    u_upper_limit = 0.35;

    % Initialize integrator (e.g. when t==0)
   
    persistent error_int;
    if( init_flag )   
        error_int = 0;
        
    end  

    % Perform "PI with rate feedback"
    error = y_c - y;  % Error between command and response
    error_int = error_int + P.Ts*error; % Update integrator
    u = kp*error + ki*error_int - kd*y_dot ;

    % Output saturation & integrator clamping
    %   - Limit u to u_upper_limit & u_lower_limit
    %   - Clamp if error is driving u past limit
    if u > u_upper_limit
        u = u_upper_limit;
        if ki*error>0
            error_int = error_int - P.Ts*error;
        end
    elseif u < u_lower_limit
        u = u_lower_limit;
        if ki*error<0
            error_int = error_int - P.Ts*error;
        end
    end
    
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% alt
%   - regulate altitude with throttle
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function u = PIR_alt(h_c, h_hat, Vd_hat, init_flag, P)

    % Set up PI with rate feedback
    y_c = h_c;   % Command
    y = h_hat;   % Feedback
    kp = P.alt_kp;
    ki = P.alt_ki;
    kd = P.alt_kd;
    y_dot = Vd_hat;
    u_lower_limit = 0.1;
    u_upper_limit = 0.9;

    % Initialize integrator (e.g. when t==0)
    start_help = 0;
    persistent error_int;
    if( init_flag )   
        error_int = 0;
        start_help = 0.5;
    end  

    % Perform "PI with rate feedback"
    error = min(y_c - y, 10);  % Error between command and response
    error_int = error_int + P.Ts*error; % Update integrator
    u = kp*error + ki*error_int - kd*y_dot +start_help;

    % Output saturation & integrator clamping
    %   - Limit u to u_upper_limit & u_lower_limit
    %   - Clamp if error is driving u past limit
    if u > u_upper_limit
        u = u_upper_limit;
        if ki*error>0
            error_int = error_int - P.Ts*error;
        end
    elseif u < u_lower_limit
        u = u_lower_limit;
        if ki*error<0
            error_int = error_int - P.Ts*error;
        end
    end
    
end
