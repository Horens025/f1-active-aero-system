function results = lap_time_comparison(lookup)
% LAP_TIME_COMPARISON Quasi-steady F1 lap model comparing Fixed HD, Fixed LD, and Active Aero.

if nargin < 1
    lookup = postprocess_active_aero();
end

% Vehicle & Aerodynamic Parameters
m = 798.0;              % F1 car mass [kg]
g = 9.81;
rho = 1.225;
P_max = 735000.0;       % Peak power [W] (~985 hp)
mu_x = 1.65;            % Longitudinal tire friction coefficient
mu_y = 1.80;            % Lateral tire friction coefficient
A_fw = 0.90;            % Front wing reference area [m^2]
A_rw = 0.4725;          % Rear wing reference area [m^2]
ClA_floor = 1.85;       % Underfloor/diffuser baseline downforce area [m^2]
CdA_body  = 0.68;       % Chassis + wheel baseline drag area [m^2]

% Benchmark 5.8 km Grand Prix Circuit Segments: [length_m, radius_m (Inf=straight)]
segments = [
    950, Inf;   % Main straight
    180,  45;   % Turn 1 hairpin
    420, Inf;   % Exit straight
    260, 110;   % Fast chicane entry
    220,  95;   % Fast chicane exit
    780, Inf;   % Back straight 1
    310, 160;   % High-speed sweeper
    190,  55;   % Technical left-hander
    640, Inf;   % Straight 3
    240,  75;   % Medium corner
    210,  65;   % Medium-slow corner
    880, Inf;   % Back straight 2 (DRS / Active Aero zone)
    260,  85;   % Final chicane
    260, 130    % Final corner onto main straight
];

ds = 5.0; % 5 m spatial step
x_track = []; R_track = [];
cur_x = 0.0;
for k = 1:size(segments, 1)
    L = segments(k, 1);
    R = segments(k, 2);
    n_step = round(L / ds);
    x_seg = cur_x + (0:n_step-1)' * ds;
    x_track = [x_track; x_seg]; %#ok<AGROW>
    R_track = [R_track; repmat(R, n_step, 1)]; %#ok<AGROW>
    cur_x = cur_x + n_step * ds;
end
N = length(x_track);

configs = {'Fixed_High_DF_30deg', 'Fixed_Low_Drag_0deg', 'Active_Aero_0_to_30deg'};
results = struct();

for cIdx = 1:numel(configs)
    cfg = configs{cIdx};
    v_lim = zeros(N, 1);
    flap_arr = zeros(N, 1);

    % 1. Cornering speed limit at every track station
    for i = 1:N
        if isinf(R_track(i))
            v_lim(i) = 115.0;
            flap_target = 0.0;
        else
            % Estimate steering wheel angle (12:1 rack * Ackermann angle, wheelbase = 3.6 m)
            steer_deg = 12.0 * rad2deg(atan(3.6 / R_track(i)));
            if strcmp(cfg, 'Fixed_High_DF_30deg')
                flap_target = 30.0;
            elseif strcmp(cfg, 'Fixed_Low_Drag_0deg')
                flap_target = 0.0;
            else
                flap_target = active_aero_controller(70.0, steer_deg, false, 30.0);
            end
            ClA = ClA_floor + A_fw * lookup.front_wing.Cl(flap_target) + A_rw * lookup.rear_wing.Cl(flap_target);
            denom = (m / R_track(i)) - 0.5 * rho * mu_y * ClA;
            if denom <= 0.1
                v_lim(i) = 115.0;
            else
                v_lim(i) = min(115.0, sqrt((mu_y * m * g) / denom));
            end
        end
        flap_arr(i) = flap_target;
    end

    % 2. Forward acceleration pass
    v_fwd = zeros(N, 1);
    v_fwd(1) = min(v_lim(1), v_lim(end));
    prev_flap = 30.0;
    for i = 1:N-1
        v = max(v_fwd(i), 10.0);
        steer_deg = 0.0;
        if ~isinf(R_track(i)), steer_deg = 12.0 * rad2deg(atan(3.6 / R_track(i))); end

        if strcmp(cfg, 'Fixed_High_DF_30deg')
            flap = 30.0;
        elseif strcmp(cfg, 'Fixed_Low_Drag_0deg')
            flap = 0.0;
        else
            [flap, ~] = active_aero_controller(v, steer_deg, false, prev_flap);
        end
        prev_flap = flap;

        ClA = ClA_floor + A_fw * lookup.front_wing.Cl(flap) + A_rw * lookup.rear_wing.Cl(flap);
        CdA = CdA_body  + A_fw * lookup.front_wing.Cd(flap) + A_rw * lookup.rear_wing.Cd(flap);
        F_df = 0.5 * rho * v^2 * ClA;
        F_dr = 0.5 * rho * v^2 * CdA;
        F_drive = min(P_max / v, mu_x * (m * g + F_df));
        a_net = (F_drive - F_dr) / m;
        v_next = sqrt(max(0.0, v^2 + 2.0 * a_net * ds));
        v_fwd(i+1) = min(v_next, v_lim(i+1));
    end

    % 3. Backward braking pass (braking uses Corner Mode = 30 deg for Active Aero)
    v_prof = v_fwd;
    for i = N:-1:2
        v = v_prof(i);
        if strcmp(cfg, 'Fixed_Low_Drag_0deg')
            flap_b = 0.0;
        else
            flap_b = 30.0;
        end
        ClA = ClA_floor + A_fw * lookup.front_wing.Cl(flap_b) + A_rw * lookup.rear_wing.Cl(flap_b);
        CdA = CdA_body  + A_fw * lookup.front_wing.Cd(flap_b) + A_rw * lookup.rear_wing.Cd(flap_b);
        F_df = 0.5 * rho * v^2 * ClA;
        F_dr = 0.5 * rho * v^2 * CdA;
        a_brake = (mu_x * (m * g + F_df) + F_dr) / m;
        v_prev_max = sqrt(v^2 + 2.0 * a_brake * ds);
        if v_prev_max < v_prof(i-1)
            v_prof(i-1) = v_prev_max;
            if strcmp(cfg, 'Active_Aero_0_to_30deg')
                flap_arr(i-1) = 30.0;
            end
        end
    end

    v_avg = 0.5 * (v_prof(1:end-1) + v_prof(2:end));
    lap_time_s = sum(ds ./ v_avg);
    top_speed_kmh = max(v_prof) * 3.6;

    results.(cfg).lap_time_s = lap_time_s;
    results.(cfg).top_speed_kmh = top_speed_kmh;
    results.(cfg).v_prof = v_prof;
    results.(cfg).flap_arr = flap_arr;

    fprintf('%-24s | Lap Time: %6.3f s | Top Speed: %6.2f km/h\n', cfg, lap_time_s, top_speed_kmh);
end

figure('Name', 'Lap Time Comparison', 'Position', [120 120 1100 600]);
subplot(2,1,1); hold on; grid on;
plot(x_track, results.Fixed_High_DF_30deg.v_prof * 3.6, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Fixed High-DF (30 deg)');
plot(x_track, results.Fixed_Low_Drag_0deg.v_prof * 3.6, 'b:', 'LineWidth', 1.5, 'DisplayName', 'Fixed Low-Drag (0 deg)');
plot(x_track, results.Active_Aero_0_to_30deg.v_prof * 3.6, 'g-', 'LineWidth', 2.0, 'DisplayName', 'Active Aero (0-30 deg)');
ylabel('Speed [km/h]'); title('F1 Circuit Speed Trace Comparison'); legend('Location', 'best');

subplot(2,1,2); hold on; grid on;
stairs(x_track, results.Active_Aero_0_to_30deg.flap_arr, 'k-', 'LineWidth', 1.6);
xlabel('Track Distance [m]'); ylabel('Active Flap Angle [deg]');
title('Active Aero Mode Switching (0 deg = Straight Mode, 30 deg = Corner/Braking Mode)');
ylim([-5 35]);
saveas(gcf, fullfile('..', 'results', 'figures', 'matlab_lap_comparison.png'));
end
