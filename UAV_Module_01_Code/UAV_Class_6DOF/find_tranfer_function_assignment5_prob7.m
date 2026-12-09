%s=tf('s');
[A,B] =linearize_uavsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = H(10,2)

figure
hold on
plot(out.time_s, out.p_dps, 'b', ...  % uavsim output 
out.time_s, step(1*S, out.time_s),'r:'); % linear step
legend('p UAVSim', 'transfer function H(kp,kda)')
xlabel('time (s)')
ylabel('body rate dps')