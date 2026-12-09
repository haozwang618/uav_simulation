% uavsim_forces_moments.m
%
% Generation of forces and moments acting on vehicle for uavsim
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
function out = uavsim_forces_moments(uu, P)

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
    delta_e = deltas(1); % Elevator, radians
    delta_a = deltas(2); % Aileron, radians
    delta_r = deltas(3); % Rudder, radians
    delta_t = deltas(4); % Throttle, 0-1

    % Your code goes below...
    R_ned2b = eulerToRotationMatrix(phi,theta,psi);

    % compute wind vector in body frame (wind_ned is an input)
    %wind_b = zeros(3,1);
    wind_b = R_ned2b * wind_ned;

    % compute airspeed Va, angle-of-attack alpha, side-slip beta
    %Va=0;
    %alpha=0;
    %beta=0;
    va_b = (vg_b - wind_b);
   
    [Va, alpha, beta] = makeVaAlphaBeta(va_b);

    Q = 0.5*P.rho*Va*Va; %dynamic pressure

    %initialize the values first
    C_L = 0;
    C_D = 0;
    C_m = 0;
    C_Y = 0;
    C_ell = 0;
    C_n = 0;
    % Longitudinal Aero Coefficients
    % if there is no Va don't caluculate this
    tol = 0.0001;
    if abs(Va) > tol

        pc_ratio = (P.c/(2*Va));
        C_L = P.C_L_0 + (P.C_L_alpha * alpha) + P.C_L_q *( pc_ratio * q) + (P.C_L_delta_e * delta_e);
    
        C_D = P.C_D_0 + abs((P.C_D_alpha * alpha)) + abs(P.C_D_q *(pc_ratio * q)) + abs((P.C_D_delta_e * delta_e));
    
        C_m = P.C_m_0 + (P.C_m_alpha * alpha) + P.C_m_q *(pc_ratio * q) + (P.C_m_delta_e * delta_e);

    % Lateral Aero Coefficients
        pb_ratio = (P.b/(2*Va));
        C_Y = P.C_Y_0 + (P.C_Y_beta * beta) + P.C_Y_p *( pb_ratio * p) + P.C_Y_r *( pb_ratio * r) ...
        + (P.C_Y_delta_a * delta_a) + (P.C_Y_delta_r * delta_r);
    
        C_ell = P.C_ell_0 + (P.C_ell_beta * beta) + P.C_ell_p *( pb_ratio * p) + P.C_ell_r *( pb_ratio * r) ...
        + (P.C_ell_delta_a * delta_a) + (P.C_ell_delta_r * delta_r);
    
        C_n   = P.C_n_0 + (P.C_n_beta * beta) + P.C_n_p *( pb_ratio * p) + P.C_n_r *( pb_ratio * r) ...
        + (P.C_n_delta_a * delta_a) + (P.C_n_delta_r * delta_r);
    end

    % Create and combine Forces
    f_grav_ned=P.mass*[0; 0; P.gravity]; % Newtons 

    f_grav_b = R_ned2b * f_grav_ned;
    %f_grav_b = zeros(3,1);
    

    %f_aero_b = zeros(3,1);
    f_lift = Q*P.S_wing*C_L;
    f_drag = Q*P.S_wing*C_D;
    f_yaero = Q*P.S_wing*C_Y;

    %converting the drag and lift to body frame
    fxz_aero = [cos(alpha) -sin(alpha); sin(alpha) cos(alpha)]* [-f_drag;-f_lift];
    f_aero_b = [fxz_aero(1); f_yaero; fxz_aero(2)];


    %f_prop_b = zeros(3,1);
    prop_coeff = P.rho*P.C_prop*P.S_prop;
    Va_diff = delta_t * (P.k_motor - Va);
    Va_exit = Va + Va_diff;
    f_prop_b = prop_coeff * Va_exit * Va_diff; 
    
    f_b = f_grav_b + f_aero_b + [f_prop_b; 0 ;0];

    % Create and combine Moments    
    %m_aero_b = zeros(3,1);
    l_aero = Q * P.S_wing * P.b * C_ell;
    m_aero = Q * P.S_wing * P.c * C_m;
    n_aero = Q * P.S_wing * P.b * C_n;
    m_aero_b = [l_aero; m_aero; n_aero];

    %m_prop_b = zeros(3,1);
    m_prop_b = [-P.k_Tp*(P.k_omega*delta_t)^2; 0; 0];
    m_b = m_aero_b + m_prop_b;

    %m_b=[0;   0;   0.005];
    % Compile function output
    out = [f_b; m_b]; % Length 3+3=6

    
end