% makeVaAlphaBeta.m: Create airspeed, angle-of-attack and sideslip from 
%   a wind-relative airspeed vector
%
%   [Va alpha beta] = makeVaAlphaBeta(v_rel_b)
%      Inputs: 
%        v_rel_b: 3-element vector representing wind-relative airspeed
%                 in body coordinates
%      Outputs:
%        Va:      Airspeed (scalar). (units are same as input vector)
%        alpha:   Angle-of-attack, radians
%        beta:    Sideslip, radians
%
function [Va alpha beta] = makeVaAlphaBeta(v_rel_b)

    % Replace the following with appropriate code
    alpha = atan2(v_rel_b(3), v_rel_b(1));
    beta = asin(v_rel_b(2)/norm(v_rel_b));
    if beta ~= 0
        Va = v_rel_b(2)/sin(beta);
    elseif alpha ~=0
        Va = v_rel_b(3)/sin(alpha);
    else
        Va = 0;
    end
end
