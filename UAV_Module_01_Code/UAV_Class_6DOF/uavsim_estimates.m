% uavsim_estimates.m
%
% Generation of feedback state estimates for uavsim
%
% Inputs:
%   Measurements
%   Time
%
% Outputs:
%   Feedback state estimates
%
% Developed for JHU EP 525.461, UAV Systems & Control
% Adapted from design project in "Small Unmanned Aircraft: Theory and
% Practice", RWBeard & TWMcClain, Princeton Univ. Press, 2012
%   
function out = uavsim_estimates(uu,P)

    % Extract variables from input vector uu
    %   uu = [meas(1:18); time(1)];
    k=(1:18);               meas=uu(k);   % Sensor Measurements
    k=k(end)+(1);           time=uu(k);   % Simulation time, s

    % Extract mesurements
    k=1;
    pn_gps = meas(k); k=k+1; % GPS North Measurement, m
    pe_gps = meas(k); k=k+1; % GPS East Measurement, m
    alt_gps= meas(k); k=k+1; % GPS Altitude Measurement, m
    Vn_gps = meas(k); k=k+1; % GPS North Speed Measurement, m/s
    Ve_gps = meas(k); k=k+1; % GPS East Speed Measurement, m/s
    Vd_gps = meas(k); k=k+1; % GPS Downward Speed Measurement, m/s
    p_gyro = meas(k); k=k+1; % Gyro Body Rate Meas. about x, rad/s
    q_gyro = meas(k); k=k+1; % Gyro Body Rate Meas. about y, rad/s
    r_gyro = meas(k); k=k+1; % Gyro Body Rate Meas. about z, rad/s
    ax_accel = meas(k); k=k+1; % Accelerometer Meas along x, m/s/s
    ay_accel = meas(k); k=k+1; % Accelerometer Meas along y, m/s/s
    az_accel = meas(k); k=k+1; % Accelerometer Meas along z, m/s/s
    static_press = meas(k); k=k+1; % Static Pressure Meas., N/m^2
    diff_press = meas(k); k=k+1; % Differential Pressure Meas., N/m^2
    psi_mag = meas(k); k=k+1; % Yaw Meas. from Magnetometer, rad
    future_use = meas(k); k=k+1;
    future_use = meas(k); k=k+1;
    future_use = meas(k); k=k+1;

    % Filter raw measurements
    persistent lpf_static_press ...
               lpf_diff_press ...
               lpf_p_gyro ...
               lpf_q_gyro ...
               lpf_r_gyro ...
               lpf_psi_mag
    if(time==0)
        % Filter initializations
        lpf_static_press = static_press;
        lpf_diff_press = diff_press;
        lpf_p_gyro = p_gyro;
        lpf_q_gyro = q_gyro;
        lpf_r_gyro = r_gyro;
        lpf_psi_mag = psi_mag;
    end
    % NOTE: You need to modify LPF(), see below end of this file.
    lpf_static_press = LPF(static_press,lpf_static_press,P.tau_static_press,P.Ts);
    lpf_diff_press   = LPF(diff_press,lpf_diff_press,P.tau_diff_press,P.Ts);
    lpf_p_gyro = LPF(p_gyro,lpf_p_gyro,P.tau_gyro,P.Ts);
    lpf_q_gyro = LPF(q_gyro,lpf_q_gyro,P.tau_gyro,P.Ts);
    lpf_r_gyro = LPF(r_gyro,lpf_r_gyro,P.tau_gyro,P.Ts);
    lpf_psi_mag = LPF(psi_mag,lpf_psi_mag,P.tau_mag,P.Ts);
    
    % Estimate barometric altitude from static pressure
    P0 = 101325;  % Standard pressure at sea level, N/m^2
    R = 8.31432;  % Universal gas constant for air, N-m/(mol-K)
    M = 0.0289644;% Standard molar mass of atmospheric air, kg/mol
    T = 5/9*(P.air_temp_F-32)+273.15; % Air temperature in Kelvin
    P_launch = P0 *exp((-M*P.gravity/(R*T))* P.h0_ASL);

    h_baro = ((-R*T)/(M*P.gravity)) *log(lpf_static_press/P_launch); % Altitude estimate using Baro altimeter, meters above h0_ASL

    % Estimate airspeed from pitot tube differential pressure measurement
    Va_pitot = sqrt((2/P.rho)*lpf_diff_press); % Airspeed estimate using pitot tube, m/s

    % EKF to estimate roll and pitch attitude
    gyro_noise_sq = P.sigma_noise_gyro * P.sigma_noise_gyro;
    accel_noise_sq = P.sigma_noise_accel* P.sigma_noise_accel;
    Q_att = [gyro_noise_sq 0;0 gyro_noise_sq]; % Continuous-time process noise matrix
    R_att = [accel_noise_sq 0 0; 0 accel_noise_sq 0;0 0 accel_noise_sq] * 10e4; % Measurement noise covariance matrix
    persistent xhat_att P_att
    if(time==0)
        xhat_att=[0;0]; % States: [phi; theta]
        %1-sigma
        start_sig = [deg2rad(5) deg2rad(5)];
        P_att=diag(start_sig.^2);
    end
    N=10; % Number of sub-steps for propagation each sample period
    tf = P.Ts/N;
    for i=1:N % Prediction step (N sub-steps)
        phi=xhat_att(1); 
        theta=xhat_att(2);
        temp = [1 sin(phi)*tan(theta) cos(phi)*tan(theta); 0 cos(phi) -sin(phi)];

        f_att = temp * [p_gyro;q_gyro;r_gyro]; % State derivatives, xdot = f(x,...)

        term11 = q_gyro*cos(phi)*tan(theta) - r_gyro*sin(phi)*tan(theta);
        term12 = (q_gyro*sin(phi)+r_gyro*cos(phi))*(1+tan(phi)*tan(phi));
        term21 =-q_gyro*sin(phi) - r_gyro*cos(phi);
        term22 =0;
        A_att = [term11 term12; term21 term22]; % Linearization (Jacobian) of f(x,...) wrt x
        
        xhat_att = xhat_att + tf*f_att; % States propagated to sub-step N
        P_att = P_att+ tf*(A_att*P_att + P_att*A_att'+ Q_att); % Covariance matrix propagated to sub-step N
        P_att = real(.5*P_att + .5*P_att'); % Make sure P stays real and symmetric
    end
    y_att = [ax_accel; ay_accel; az_accel]; % Vector of actual measurements
    
    phi=xhat_att(1); 
    theta=xhat_att(2);
    h_first = cross([p_gyro; q_gyro; r_gyro],[Va_pitot*cos(theta); 0; Va_pitot*sin(theta)]);
    h_second = -P.gravity*[-sin(theta); cos(theta)*sin(phi); cos(theta)*cos(phi)];
    h_att = h_first + h_second; % Mathematical model of measurements based on xhat
    
    C_term11 =0;
    C_term12 = q_gyro * Va_pitot *cos(theta) + P.gravity*cos(theta);
    C_term21 = -P.gravity*cos(phi)*cos(theta);
    C_term22 = -r_gyro*Va_pitot*sin(theta) - p_gyro*Va_pitot*cos(theta)+P.gravity*sin(phi)*sin(theta);
    C_term31 = P.gravity*sin(phi)*cos(theta);
    C_term32 = q_gyro*Va_pitot*sin(theta) + P.gravity*cos(phi)*sin(theta);
    C_att = [C_term11 C_term12; C_term21 C_term22; C_term31 C_term32]; % Linearization (Jacobian) of h(x,...) wrt x

    Presid = C_att*P_att*C_att' + R_att;
    resid_x_unc = sqrt(Presid(1,1));
    resid_y_unc = sqrt(Presid(2,2));
    resid_z_unc = sqrt(Presid(3,3));
    resid = y_att-h_att;

    L_att = P_att*C_att'*inv(C_att*P_att*C_att' + R_att); % Kalman Gain matrix
    I_att = eye(length(xhat_att));
    P_att = (I_att - L_att*C_att)*P_att; % Covariance matrix updated with measurement information
    xhat_att = xhat_att + L_att*(y_att - h_att); % States updated with measurement information
    xhat_att = mod(xhat_att+pi,2*pi)-pi; % xhat_att are attitudes, make sure they stay within +/-180degrees 
    phi_hat_unc   = sqrt(P_att(1,1)); % EKF-predicted uncertainty in phi estimate, rad 
    theta_hat_unc = sqrt(P_att(2,2)); % EKF-predicted uncertainty in theta estimate, rad 

    % Use GPS for NE position, and ground velocity vector
    persistent pn_prev pe_prev xhat_gps P_gps 
    if time == 0
     
        pn_prev = -1;
        pe_prev = -1;
        xhat_gps = [pn_gps; pe_gps; -alt_gps; Vn_gps; Ve_gps; Vd_gps];
        P_gps = diag([1.2 1.2 1.2 0.5 0.5 0.5].^2);
    end
    new_gps = ~isequal(pn_gps,pn_prev) || ~isequal(pe_gps,pe_prev);
    Q_gps =diag([0.1 0.1 0.1 0.2 0.2 0.2].^2); % Continuous-time process noise matrix
    R_gps=diag([2 2 2 .1 .1 .1].^2);
    ned_accel = eulerToRotationMatrix(xhat_att(1),xhat_att(2), psi_mag)' *y_att + [0;0;P.gravity];
    for i = 1:N
        
        f_gps = [xhat_gps(4); xhat_gps(5); xhat_gps(6); ned_accel(1); ned_accel(2); ned_accel(3)];
        A_gps = [0 0 0 1 0 0; ...
                 0 0 0 0 1 0;
                 0 0 0 0 0 1;
                 0 0 0 0 0 0;
                 0 0 0 0 0 0;
                 0 0 0 0 0 0
                ];
        xhat_gps = xhat_gps + tf*f_gps; % States propagated to sub-step N
        P_gps = P_gps+ tf*(A_gps*P_gps + P_gps*A_gps'+ Q_gps); % Covariance matrix propagated to sub-step N
        P_gps = real(.5*P_gps + .5*P_gps'); % Make sure P stays real and symmetric
    end

    %take gps reading
    if new_gps
        y_gps = [pn_gps; pe_gps; -alt_gps; Vn_gps; Ve_gps; Vd_gps]; 
        h_gps = [xhat_gps(1); xhat_gps(2); xhat_gps(3); xhat_gps(4); xhat_gps(5); xhat_gps(6)];
        C_gps = [1 0 0 0 0 0;
                 0 1 0 0 0 0;
                 0 0 1 0 0 0;
                 0 0 0 1 0 0;
                 0 0 0 0 1 0;
                 0 0 0 0 0 1
            ];
        % Kalman Gain matrix, nxm
        %  L: weightings to map measurement residuals into state estimates
        L_gps = P_gps*C_gps'*inv(C_gps*P_gps*C_gps' + R_gps);
        
        % States updated with measurement information
        xhat_gps = xhat_gps + L_gps*(y_gps - h_gps); % function of xhat, L, ymeas and h
        
        % Covariance matrix updated with measurement information
        I = eye(length(xhat_gps)); % nxn identity matrix
        P_gps = (I - L_gps*C_gps)*P_gps; % function of I, L, C & P
        P_gps = real(.5*P_gps + .5*P_gps'); % Make sure P stays real and symmetric   
    end
    
    %remember the previous
    pn_prev = pn_gps; 
    pe_prev = pe_gps;
    % estimate states
    pn_hat    = xhat_gps(1);
    pe_hat    = xhat_gps(2);
    h_hat     = h_baro;
    Va_hat    = Va_pitot;
    phi_hat   = xhat_att(1);
    theta_hat = xhat_att(2);
    psi_hat   = lpf_psi_mag;
    p_hat     = lpf_p_gyro;
    q_hat     = lpf_q_gyro;
    r_hat     = lpf_r_gyro;
    Vn_hat    = xhat_gps(4);
    Ve_hat    = xhat_gps(5);
    Vd_hat    = xhat_gps(6);
    wn_hat    = 0;
    we_hat    = 0;
    
    % Compile output vector
    out = [...
            pn_hat;...    % 1
            pe_hat;...    % 2
            h_hat;...     % 3
            Va_hat;...    % 4
            phi_hat;...   % 5
            theta_hat;... % 6
            psi_hat;...   % 7
            p_hat;...     % 8
            q_hat;...     % 9 
            r_hat;...     % 10
            Vn_hat;...    % 11
            Ve_hat;...    % 12
            Vd_hat;...    % 13
            wn_hat;...    % 14
            we_hat;...    % 15
            phi_hat_unc;...   % 16
            theta_hat_unc;... % 17
            resid(1); % future use
            resid(2); % future use
            resid(3); % future use
            resid_x_unc; % future use
            resid_y_unc; % future use
            resid_z_unc; % future use
        ]; % Length: 23
    
end 

function y = LPF(u,yPrev,tau,Ts)
%
%  Y(s)       a           1
% ------ = ------- = -----------,  tau: Filter time contsant, s
%  U(s)     s + a     tau*s + 1         ( tau = 1/a )
%
alpha_LPF = exp(-Ts/tau);
y = alpha_LPF*yPrev + (1-alpha_LPF)*u;

end
