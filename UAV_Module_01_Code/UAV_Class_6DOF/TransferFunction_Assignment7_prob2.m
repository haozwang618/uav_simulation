[A,B] =linearize_uavsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
S = H(11,1)
models.G_de2q
t = linspace(0,8, 800);
figure
hold on
plot(t, step(models.G_de2q,t), 'b', ...  % uavsim output 
t, step(S,t),'r:'); % linear step
legend('simplified linear de2q', 'high fidelity transfer function H(kq,kde)')
xlabel('time (s)')
ylabel('body rate dps')
