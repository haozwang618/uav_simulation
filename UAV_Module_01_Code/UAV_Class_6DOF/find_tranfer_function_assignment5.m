%s=tf('s');
[A,B] =linearize_uavsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = H(11,1)

figure
hold on
plot(out.time_s, out.q_dps, 'b', ...  % uavsim output 
out.time_s, step(0.001*S, out.time_s),'r:'); % linear step
legend('q UAVSim', 'transfer function H(kq,kde)')
xlabel('time (s)')
ylabel('body rate dps')