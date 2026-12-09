function models = compute_tf_models(P)
% Compute the simplified linear transfer function models that will be used
% to analytically develop autopilot control PID gains.
%
%   models = compute_tf_models(P)
%
%   Inputs:
%      P:       uavsim paramter structure
%
%   Outputs:
%      models:  Structure containing resulting simplified tranfer function
%               models, as well as coefficients used to create the TF
%               models.  (Having access to the coefficients will be useful
%               in developing the autopilot gains.)
%
% Developed for JHU EP 525.461, UAV Systems & Control
% Adapted from design project in "Small Unmanned Aircraft: Theory and
% Practice", RWBeard & TWMcClain, Princeton Univ. Press, 2012
%   

    % Define Laplace s
    s=tf('s');

    %
    % Aileron channel coefficients and models
    %
    [vg, gamma, course] = makeVgGammaCourse([P.u0 P.v0 P.w0]);
    Q = 0.5* P.rho *P.Va0 *P.Va0;
    c_gam = (P.Jx*P.Jz) - (P.Jxz *P.Jxz);
    coef = Q*P.S_wing*P.b;

    models.a_phi1 = -coef* ((P.Jz*P.C_ell_p + P.Jxz*P.C_n_p)/c_gam)*(P.b/(2*P.Va0));
    models.a_phi2 = coef* ((P.Jz*P.C_ell_delta_a + P.Jxz*P.C_n_delta_a)/c_gam);

    models.G_da2p = minreal(zpk(models.a_phi2/(s+models.a_phi1)), 1e-3);
    models.G_da2phi = minreal(zpk(models.G_da2p/s),1e-3);

    %models.G_phi2chi = minreal(zpk(((P.gravity/vg)/s) * models.G_da2phi), 1e-3);
    models.G_phi2chi = minreal(zpk((P.gravity/vg)/s) , 1e-3);
        
    %
    % Elevator channel coefficients and models
    %

    coef2 = Q*P.S_wing*P.c;

    models.a_theta1 = -coef2*P.c/(2*P.Va0*P.Jy) * P.C_m_q;
    models.a_theta2 = -coef2*P.C_m_alpha/P.Jy;
    models.a_theta3 = coef2*P.C_m_delta_e/P.Jy;

    a_theta_denom = s^2 + models.a_theta1*s + models.a_theta2;
    models.G_de2q = zpk(models.a_theta3 * s/ a_theta_denom);
    models.G_de2theta = minreal(zpk(models.G_de2q/s), 1e-3);
    %models.G_theta2h  = minreal(zpk((P.Va0/s)*models.G_de2theta), 1e-3);
    models.G_theta2h  = minreal(zpk((P.Va0/s)), 1e-3);

    %
    % Throttle channel coefficients and models
    %

    coef3 = P.rho * P.C_prop * P.S_prop/P.mass;
    coef4 = P.rho * P.Va0 * P.S_wing/P.mass;
    mot_va_diff = (P.k_motor -P.Va0);
    
    models.a_V1 = -coef3 *(P.delta_t0*(1-2*P.delta_t0)*mot_va_diff - P.delta_t0*P.Va0)...
        + coef4*(P.C_D_0+ P.C_D_alpha*P.alpha0+ P.C_D_delta_e*P.delta_e0);

   
    models.a_V2 = coef3 * mot_va_diff *(P.Va0 + 2*P.delta_t0 *mot_va_diff);
    
    models.a_V3 = P.gravity *cos(P.theta0 - P.alpha0);

    models.G_dt2Va = minreal(zpk(models.a_V2/(s + models.a_V1)), 1e-3);
    models.G_theta2Va = minreal(zpk(-models.a_V3/(s + models.a_V1)), 1e-3);
    
end