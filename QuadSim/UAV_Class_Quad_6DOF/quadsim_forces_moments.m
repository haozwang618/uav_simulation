% quadsim_forces_moments.m
%
% Generation of forces and moments acting on vehicle for quadsim
%
% Inputs:
%   Wind in NED frame
%   Control surfaces
%   UAV States
%   Time
%
% Outputs:
%   Forces in body frame
%   Moments in body frame
%
% Developed for JHU EP 525.461, UAV Systems & Control
% Adapted from design project in "Small Unmanned Aircraft: Theory and
% Practice", RWBeard & TWMcClain, Princeton Univ. Press, 2012
%   
function out = quadsim_forces_moments(uu, P)

    % Extract variables from input vector uu
    %   uu = [wind_ned(1:3); deltas(1:4); x(1:12); time(1)];
    k=(1:3);          wind_ned=uu(k);   % Total wind vector, ned, m/s
    k=k(end)+(1:4);   deltas=uu(k);     % Control surface commands: [delta_e delta_a delta_r delta_t]
    k=k(end)+(1:12);  x=uu(k);          % states
    k=k(end)+(1);     time=uu(k);       % Simulation time, s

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

    % Combine states to vector form for convenience
    P_ned = [pn; pe; pd];   % NED position, m
    vg_b  = [u; v; w];      % Groundspeed vector, body frame, m/s
    w_b   = [p; q; r];      % body rates about x,y,z, rad/s

    % Extract control commands from deltas
    delta_e = deltas(1); % Elevator, +/-
    delta_a = deltas(2); % Aileron, +/-
    delta_r = deltas(3); % Rudder, +/-
    delta_t = deltas(4); % Throttle, 0 - 1
    [delta_1, delta_2, delta_3, delta_4] = mapChannelsToMotors(delta_e,delta_a,delta_r,delta_t);

    % Your code goes below...
    R_ned2b = eulerToRotationMatrix(phi,theta,psi);
    % Prop rotation rates
    omega_1 = P.k_omega*delta_1 + P.prop_1_omega_bias;  % Propeller 1 rotation rate, rad/s (function of P.prop_1_omega_bias, etc.)
    omega_2 = P.k_omega*delta_2 + P.prop_2_omega_bias;
    omega_3 = P.k_omega*delta_3 + P.prop_3_omega_bias;
    omega_4 = P.k_omega*delta_4 + P.prop_4_omega_bias;
    
    f_b_grav = R_ned2b * P.mass * [0;0;P.gravity];
    wind_b = R_ned2b*wind_ned;
    f_b_rotorDrag = -P.mu_rotorDrag*[u - wind_b(1); v - wind_b(2);0];
    va_b = vg_b - wind_b;
    Vair = -va_b(3);

    coeff = P.rho*P.C_prop*P.S_prop;
    diff = P.k_motor - Vair;

    f_p(1) = coeff*(Vair + (omega_1/P.k_omega)*diff)*((omega_1/P.k_omega)*diff);
    f_p(2) = coeff*(Vair + (omega_2/P.k_omega)*diff)*((omega_2/P.k_omega)*diff);
    f_p(3) = coeff*(Vair + (omega_3/P.k_omega)*diff)*((omega_3/P.k_omega)*diff);
    f_p(4) = coeff*(Vair + (omega_4/P.k_omega)*diff)*((omega_4/P.k_omega)*diff);
    
    f_b_props = [0;0; -sum(f_p)]; 

    T1 = P.k_Tp * omega_1 *omega_1;
    T2 = P.k_Tp * omega_2 *omega_2;
    T3 = P.k_Tp * omega_3 *omega_3;
    T4 = P.k_Tp * omega_4 *omega_4;

    f_b=f_b_grav + f_b_rotorDrag + f_b_props;

    dx = P.L_to_motor * cos(pi/4);
    dy = P.L_to_motor * sin(pi/4);

    mx = (dy*(f_p(3) + f_p(2))- (dy*(f_p(1) + f_p(4))));
    my = (dx*(f_p(1) + f_p(3))- (dx*(f_p(2) + f_p(4))));
    mz = ((T1+T2)- (T3 + T4));
    m_b=[mx; my; mz];
    
    % Compile function output
    out = [f_b; m_b]; % Length 3+3=6
    
end
