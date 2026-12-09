phi = 12 * pi/180;
theta = 2 * pi/180;
psi = -140 *pi/180;
Rned = eulerToRotationMatrix(phi, theta,psi);
v_g_ned = [-15 -12 2];
v_w_ned = [3 4 0];
v_g_b = Rned * v_g_ned';
v_w_b = Rned * v_w_ned';
v_a_b = v_g_b - v_w_b;
disp(v_a_b)
[Va, alpha, beta] = makeVaAlphaBeta(v_a_b);
disp(['Va is: ', num2str(Va)])
disp(['alpha is: ',  num2str(alpha * 180/pi), ' degrees'])
disp(['beta is: ',  num2str(beta * 180/pi), ' degrees'])