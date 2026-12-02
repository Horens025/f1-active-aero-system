function [flap_deg, mode_name] = active_aero_controller(speed_ms, steer_deg, is_braking, prev_flap_deg)
% ACTIVE_AERO_CONTROLLER Rule-based Straight Mode vs Corner Mode controller.
%   Speed above X (55 m/s = 198 km/h) AND steering below Y (5.0 deg) AND not braking
%   -> Straight Mode (0 deg low drag)
%   Otherwise
%   -> Corner Mode (30 deg high downforce)
%   Includes a 3 m/s hysteresis band to prevent actuator chattering.

if nargin < 3, is_braking = false; end
if nargin < 4, prev_flap_deg = 30; end

V_activate_straight = 55.0;   % X = 55 m/s (198 km/h)
V_drop_to_corner    = 52.0;   % 3 m/s hysteresis
Steer_threshold_deg = 5.0;    % Y = 5.0 deg steering wheel / front-wheel threshold

if is_braking || abs(steer_deg) > Steer_threshold_deg
    flap_deg = 30.0;
    mode_name = 'Corner Mode';
elseif prev_flap_deg == 0.0
    % Already in Straight Mode: stay until speed drops below V_drop_to_corner
    if speed_ms >= V_drop_to_corner
        flap_deg = 0.0;
        mode_name = 'Straight Mode';
    else
        flap_deg = 30.0;
        mode_name = 'Corner Mode';
    end
else
    % Currently in Corner Mode: switch to Straight Mode once speed >= V_activate_straight
    if speed_ms >= V_activate_straight
        flap_deg = 0.0;
        mode_name = 'Straight Mode';
    else
        flap_deg = 30.0;
        mode_name = 'Corner Mode';
    end
end
end
