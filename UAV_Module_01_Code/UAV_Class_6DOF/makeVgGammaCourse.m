% makeVgGammaCourse.m: Create groundspeed, flight path angle (gamma) and 
%   course from a ground-relative vector in NED coordinates
%
%   [Vg gamma course] = makeVgGammaCourse(vg_ned)
%      Inputs: 
%        vg_ned:  3-element vector representing ground-relative velocity
%                 in NED coordinates
%      Outputs:
%        Vg:      Airspeed (scalar). (units are same as input vector)
%        gamma:   Vertical flight path angle, radians (+Up)
%        course:  Course (horiz. flight path angle), radians (+East-of-North)
%
function [Vg, gamma, course] = makeVgGammaCourse(vg_ned)

    % Replace the following with appropriate code (use atan2!)
    course = atan2(vg_ned(2),vg_ned(1));
    temp = vg_ned(1)/cos(course);
    gamma = atan2(-vg_ned(3), temp);
    if gamma ~= 0
        Vg = -vg_ned(3)/sin(gamma);
    elseif course ~= 0
        Vg = vg_ned(2)/sin(course);
    else
        Vg = 0;
    end
end
