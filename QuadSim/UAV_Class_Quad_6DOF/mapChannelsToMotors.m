function [delta_1, delta_2, delta_3, delta_4] = mapChannelsToMotors(delta_e,delta_a,delta_r,delta_t)
% Map quadcopter channels to motors
%
% Inputs:
%    delta_e: Elevator
%    delta_a: Aileron
%    delta_r: Rudder
%    delta_t: Throttle
%
% Outputs:
%    delta_1: front right motor
%    delta_2: back left motor
%    delta_3: front left motor
%    delta_4: back right motor

    % Map channels to motors
    %     3   1    
    %       X
    %     2   4
    mapping_m = [1 -1 1 1;-1 1 1 1;1 1 -1 1; -1 -1 -1 1];
    final = mapping_m * [delta_e; delta_a; delta_r; delta_t];
    delta_1 = max(0, min(final(1), 1)); % front right
    delta_2 = max(0, min(final(2),1)); % back left
    delta_3 = max(0, min(final(3),1)); % front left 
    delta_4 = max(0, min(final(4),1)); % back right
