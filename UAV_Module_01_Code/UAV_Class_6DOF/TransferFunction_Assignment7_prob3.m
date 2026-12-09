[A,B] =linearize_uavsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = H(10,2)
models.G_da2p
t = linspace(0,8, 800);
figure
hold on
plot(t, step(models.G_da2p,t), 'b', ...  % uavsim output 
t, step(S,t),'r:'); % linear step
legend('simplified linear da2p', 'high fidelity transfer function H(kp,kda)')
xlabel('time (s)')
ylabel('body rate dps')
