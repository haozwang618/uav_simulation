[A,B] =linearize_uavsim(P);
H = ss(A, B, eye(12), zeros(12,4) ) ;
H = minreal(H, 1e-3);
H = zpk(H);
kphi = 7; 
kda = 2;
high_da2phi =  H(kphi, kda);
G_phic2phi = PI_rateFeedback_TF(high_da2phi,P.roll_kp,P.roll_ki,P.roll_kd)
G_chic2chi = PI_rateFeedback_TF(G_phic2phi*models.G_phi2chi, ...
                        P.course_kp,P.course_ki,P.course_kd)
%t = linspace(0,20, 2000);
t = linspace(0,10, 1000);
figure
hold on
plot(t, step(G_chic2chi,t), 'b'); % linear step
%plot(out.time_s, out.course_deg, 'r')
title('chic2chi step function')
xlabel('time (s)')
ylabel('course deg')