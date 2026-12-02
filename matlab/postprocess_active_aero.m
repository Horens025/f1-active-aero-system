function lookup = postprocess_active_aero(csvPath)
% POSTPROCESS_ACTIVE_AERO Plot Cl, Cd, L/D vs flap angle and build lookup tables.
%   lookup = postprocess_active_aero('../results/aero_table.csv')

if nargin < 1
    csvPath = fullfile('..', 'results', 'aero_table.csv');
end

T = readtable(csvPath);

angles = unique(T.flap_angle_deg);
speeds = unique(T.speed_ms);

figure('Name', 'F1 Wing Aerodynamic Polars', 'Position', [100 100 1150 720]);
wings = {'front_wing', 'rear_wing'};
titles = {'Front Wing (Ground Effect)', 'Rear Wing'};

for wIdx = 1:2
    wName = wings{wIdx};
    sub80 = T(strcmp(T.wing, wName) & T.speed_ms == 80, :);
    sub80 = sortrows(sub80, 'flap_angle_deg');

    % Build 1D lookup interpolants (at 80 m/s reference) & 2D (angle, speed)
    lookup.(wName).angles = sub80.flap_angle_deg;
    lookup.(wName).Cl = griddedInterpolant(sub80.flap_angle_deg, sub80.Cl, 'pchip', 'nearest');
    lookup.(wName).Cd = griddedInterpolant(sub80.flap_angle_deg, sub80.Cd, 'pchip', 'nearest');
    lookup.(wName).LoD = griddedInterpolant(sub80.flap_angle_deg, sub80.L_over_D, 'pchip', 'nearest');

    % Plot Cl vs Angle
    subplot(2, 3, (wIdx-1)*3 + 1); hold on; grid on;
    for s = speeds'
        row = sortrows(T(strcmp(T.wing, wName) & T.speed_ms == s, :), 'flap_angle_deg');
        plot(row.flap_angle_deg, row.Cl, '-o', 'LineWidth', 1.6, 'DisplayName', sprintf('%d m/s', s));
    end
    xlabel('Flap Angle [deg]'); ylabel('C_L (Downforce)');
    title([titles{wIdx} ' - C_L vs Angle']); legend('Location', 'northwest');

    % Plot Cd vs Angle
    subplot(2, 3, (wIdx-1)*3 + 2); hold on; grid on;
    for s = speeds'
        row = sortrows(T(strcmp(T.wing, wName) & T.speed_ms == s, :), 'flap_angle_deg');
        plot(row.flap_angle_deg, row.Cd, '-s', 'LineWidth', 1.6, 'DisplayName', sprintf('%d m/s', s));
    end
    xlabel('Flap Angle [deg]'); ylabel('C_D (Drag)');
    title([titles{wIdx} ' - C_D vs Angle']); legend('Location', 'northwest');

    % Plot L/D vs Angle
    subplot(2, 3, (wIdx-1)*3 + 3); hold on; grid on;
    for s = speeds'
        row = sortrows(T(strcmp(T.wing, wName) & T.speed_ms == s, :), 'flap_angle_deg');
        plot(row.flap_angle_deg, row.L_over_D, '-^', 'LineWidth', 1.6, 'DisplayName', sprintf('%d m/s', s));
    end
    xlabel('Flap Angle [deg]'); ylabel('Efficiency L/D');
    title([titles{wIdx} ' - L/D vs Angle']); legend('Location', 'northeast');
end

saveas(gcf, fullfile('..', 'results', 'figures', 'matlab_aero_polars.png'));
fprintf('Built aerodynamic lookup tables for flap angles: %s deg\n', mat2str(angles'));
end
