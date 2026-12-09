function P = compute_autopilot_gains(models,P)
% Compute the autopilot gains that will be used in uavsim.
%
%   P = compute_autopilot_gains(models,P)
%
%   Inputs:
%      models:  Structure containing resulting simplified tranfer function
%               models, as well as coefficients used to create the TF
%               models.
%      P:       uavsim parameter structure
%
%   Outputs:
%      P:       uavsim parameter structure containing autopilot gains
%
% Developed for JHU EP 525.461, UAV Systems & Control
% Adapted from design project in "Small Unmanned Aircraft: Theory and
% Practice", RWBeard & TWMcClain, Princeton Univ. Press, 2012
%   

    %% select gains for roll loop

        % Roll Loop Design Parameters
        e_phi_max = deg2rad(45); % rad, Amount of roll error which causes saturation
        zeta_roll = 0.9; % Roll loop damping coefficient
    
        % Use described method to develop roll gains
        % Note: 
        %       P.delta_a_max is the max aileron deflection.
        %       models.a_phi1 and models.a_phi2 are the linear design
        %       model coefficients.
        P.roll_kp = P.delta_a_max/e_phi_max *sign(models.a_phi2);
        freq_roll= sqrt(P.roll_kp*models.a_phi2);
        P.roll_kd = (2*zeta_roll*freq_roll - models.a_phi1)/models.a_phi2;
        P.roll_ki = 0;

    %% select gains for course loop
        zeta_course = 5;
        freq_course = freq_roll / 35;
        gg_ratio = P.Va0 / P.gravity ;
        P.course_kp = 2*zeta_course*freq_course*gg_ratio;
        P.course_ki = freq_course*freq_course*gg_ratio;
        P.course_kd = 0;

    %% select gains for sideslip hold
    
        % Simulated UAV doesn't have a rudder to control
        
    %% select gains for the pitch loop, including DC gain
       e_theta_max = deg2rad(30); % rad
       zeta_pitch = 0.9;
       
       P.pitch_kp = P.delta_e_max/e_theta_max * sign(models.a_theta3);
       freq_pitch = sqrt(models.a_theta2 + P.pitch_kp*models.a_theta3);
       P.pitch_ki = 0;
       P.pitch_kd = (2*zeta_pitch*freq_pitch-models.a_theta1)/models.a_theta3;

       numer_pitch= P.pitch_kp*models.a_theta3;
       P.K_theta_DC = numer_pitch/(models.a_theta2 + numer_pitch);

    %% select gains for altitude loop
       zeta_h = 2;
       freq_h = freq_pitch/65;
       h_denom = P.K_theta_DC * P.Va0;

       P.altitude_kp = 2*zeta_h*freq_h/h_denom;
       P.altitude_ki = freq_h*freq_h/h_denom;
       P.altitude_kd = 0;

    %% airspeed hold using pitch
       zeta_v2 = 1;
       freq_v2 = freq_pitch/40;
       pitch_sp_denom = P.K_theta_DC *P.gravity;
       P.airspeed_pitch_kp = (models.a_V1 - 2*zeta_v2*freq_v2)/pitch_sp_denom;
       P.airspeed_pitch_ki = -freq_v2*freq_v2/pitch_sp_denom;
       P.airspeed_pitch_kd = 0;

    %% airspeed hold using throttle
       zeta_v = 1;
       freq_v = freq_pitch/40;
       P.airspeed_throttle_kp = (2*zeta_v*freq_v - models.a_V1)/models.a_V2;
       P.airspeed_throttle_ki = freq_v*freq_v/models.a_V2;
       P.airspeed_throttle_kd = 0;

end