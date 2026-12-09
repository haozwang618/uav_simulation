Q = 0.5*P.rho*P.Va0*P.Va0;
QS = Q*P.S_wing;
f_grav = P.mass*P.gravity;
%%
eq = @(x)[QS *(P.C_L_0 + P.C_L_alpha*x(1) + P.C_L_delta_e * x(2)) - f_grav*cos(x(3));...
    QS *(P.C_D_0 + P.C_D_alpha * x(1)) + f_grav*sin(x(3));...
    QS *P.c*(P.C_m_0 + P.C_m_alpha * x(1)+ P.C_m_delta_e * x(2))];
[sol, fval] = fsolve(eq,[0;0;0]);
%%
% syms alphaS deltaS gammaS
% eq1 = (QS *(P.C_L_0 + P.C_L_alpha*alphaS + P.C_L_delta_e * deltaS)) - (f_grav*cos(gammaS));
% eq2 = (QS *(P.C_D_0 + P.C_D_alpha * alphaS)) + (f_grav*sin(gammaS));
% eq3 = (QS *P.c*(P.C_m_0 + P.C_m_alpha * alphaS + P.C_m_delta_e * deltaS));
% sol2 = vpasolve([eq1 == 0, eq2 == 0, eq3 == 0],[alphaS, deltaS, gammaS])

fprintf('alpha: %.5f deg \ndelta_e: %.5f deg\ngamma: %.5f deg\n',rad2deg(sol(1)), rad2deg(sol(2)), rad2deg(sol(3)));
%P.theta0=double(sol2.gammaS + sol2.alphaS);    P.delta_e0=double(sol2.deltaS);      
%P.u0=double(P.Va0*cos(sol2.alphaS));           P.w0=double(P.Va0*sin(sol2.alphaS));   
P.theta0= sol(3)+sol(1);
P.delta_e0=sol(2);
P.u0=P.Va0*cos(sol(1)); 
P.w0=P.Va0*sin(sol(1));