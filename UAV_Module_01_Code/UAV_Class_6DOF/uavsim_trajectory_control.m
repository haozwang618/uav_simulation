function out = uavsim_trajectory_control(uu)
     %   uu = [estimates(1:23); time(1)];
     k = 1:23; estimates= uu(k);
     k = k(end)+1; time=uu(k);
    % Extract variables from estimates
    pn_hat       = estimates(1);  % inertial North position, m
    pe_hat       = estimates(2);  % inertial East position, m
    h_hat        = estimates(3);  % altitude, m
    Va_hat       = estimates(4);  % airspeed, m/s
    phi_hat      = estimates(5);  % roll angle, rad
    theta_hat    = estimates(6);  % pitch angle, rad
    psi_hat      = estimates(7);  % yaw angle, rad
    p_hat        = estimates(8);  % body frame roll rate, rad/s
    q_hat        = estimates(9);  % body frame pitch rate, rad/s
    r_hat        = estimates(10); % body frame yaw rate, rad/s
    Vn_hat       = estimates(11); % north speed, m/s
    Ve_hat       = estimates(12); % east speed, m/s
    Vd_hat       = estimates(13); % downward speed, m/s
    wn_hat       = estimates(14); % wind North, m/s
    we_hat       = estimates(15); % wind East, m/s    
    future_use   = estimates(16:23);

    firstTime=(time==0);
    persistent waypoint_n;
    if(firstTime)
        waypoint_n = 1;
    end
    %way points
    wp_east   = [0 400 500 500   0];
    wp_north  = [100 100 300 500 300]; % m 
    wp_alt    = [ 50  60  90  90  60]; % m 
    wp_speed  = [ 13  13  13  16  16]; % m/s 


    Va_c = wp_speed(waypoint_n);
    h_c = wp_alt(waypoint_n);

    chi_c = atan2(wp_east(waypoint_n)- pe_hat, wp_north(waypoint_n)- pn_hat);


    if norm([wp_east(waypoint_n) wp_north(waypoint_n)] - [pe_hat pn_hat]) < 20
         count = size(wp_east);
         waypoint_n = waypoint_n+1;

        if waypoint_n > count
            waypoint_n = 1;
        end
    end
    out = [Va_c; h_c; chi_c];
end