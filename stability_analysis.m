%% fig4_speed_migration.m
% Sabit Kazanc Kx (60 km/h) ile Hiz Arttikca Kutuplarin Birim Cember Disina Kayisi
clear; clc;

%% 1. Arac ve 50 Hz MPC Parametreleri
m_veh   = 1723;      % Kutle [kg]
Iz_veh  = 4175;      % Yalpalama atalet momenti [kg*m^2]
a_veh   = 1.232;     % CoG - On aks [m]
b_veh   = 1.468;     % CoG - Arka aks [m]
Cf_tire = -66900;    % On tekerlek viraj rijitligi [N/rad]
Cr_tire = -62700;    % Arka tekerlek viraj rijitligi [N/rad]

vx_nom  = 60 / 3.6;  % Nominal tasarim hizi [m/s] (60 km/h)
Ts      = 0.02;      % 50 Hz
P_hor   = 50;
M_hor   = 10;

%% 2. Nominal Hizda (60 km/h) Sabit Kazanc Kx Hesabi
[Ac_nom, Bc_nom] = build_zoh_plant(vx_nom, Cf_tire, Cr_tire, m_veh, Iz_veh, a_veh, b_veh, Ts);
C = [1, 0, 0, 0];

Sx = zeros(P_hor, 4);
Su = zeros(P_hor, M_hor);
for i = 1:P_hor
    Sx(i, :) = C * (Ac_nom^i);
    for j = 1:M_hor
        if j < M_hor
            if i >= j
                Su(i, j) = C * (Ac_nom^(i - j)) * Bc_nom;
            end
        elseif i >= M_hor
            S_sum = zeros(4, 1);
            for l = 0:(i - M_hor)
                S_sum = S_sum + (Ac_nom^l) * Bc_nom;
            end
            Su(i, M_hor) = C * S_sum;
        end
    end
end

Se = eye(P_hor) - diag(ones(P_hor - 1, 1), 1);
Se = Se(1:end-1, :);

Qy = (1.0^2) * eye(P_hor);
Qu = (3.0^2) * eye(M_hor);
Qe = (1.5^2) * (Se' * Se);

H  = Su' * Qy * Su + Qu + Su' * Qe * Su;
e1 = [1, zeros(1, M_hor - 1)];
Kx_fixed = e1 * (H \ (Su' * Qy * Sx + Su' * Qe * Sx));

%% 3. Hiz Taramasi: Kutuplarin Birim Cember Disina Hareketi
v_sweep = 40:5:220;                 % Surekli yorunge icin ince tarama [km/h]
v_marks = [60, 90, 120, 160, 200, 220]; % Vurgulanacak hiz noktalari [km/h]

poles_sweep = zeros(4, length(v_sweep));
for k = 1:length(v_sweep)
    [Ac_v, Bc_v] = build_zoh_plant(v_sweep(k)/3.6, Cf_tire, Cr_tire, m_veh, Iz_veh, a_veh, b_veh, Ts);
    poles_sweep(:, k) = eig(Ac_v - Bc_v * Kx_fixed);
end

% Komut penceresine ozet yazdir
fprintf('Sabit Kazanc Kx (60 km/h) Hiz Taramasi:\n');
for vm = v_marks
    idx = find(v_sweep == vm, 1);
    rho = max(abs(poles_sweep(:, idx)));
    durum = 'Kararli';
    if rho >= 1.0, durum = 'KARARSIZ (|z| > 1)'; end
    fprintf('  v = %3d km/h  |  rho(A_cl) = %.5f  ->  %s\n', vm, rho, durum);
end

%% 4. Cizim (Sol: Tam Birim Cember | Sag: Yakinlastirilmis Kutup Kayisi)
th = linspace(0, 2*pi, 500);
fig = figure('Color', 'w', 'Position', [100 120 1080 460]);

% --- Panel (a): Tam Birim Cember ---
subplot(1, 2, 1); hold on; grid on; box on; axis equal;
plot(cos(th), sin(th), 'b-', 'LineWidth', 1.8, 'DisplayName', 'Unit Circle |z| = 1');
xline(0, ':', 'Color', [0.7 0.7 0.7], 'HandleVisibility', 'off');
yline(0, ':', 'Color', [0.7 0.7 0.7], 'HandleVisibility', 'off');

% Tum hiz yorungesi (gri ince iz)
plot(real(poles_sweep(:)), imag(poles_sweep(:)), '.', 'Color', [0.65 0.65 0.65], ...
    'MarkerSize', 5, 'HandleVisibility', 'off');

cols = [0.01 0.16 0.33;  % 60 km/h
        0.10 0.45 0.75;  % 90 km/h
        0.12 0.55 0.30;  % 120 km/h
        0.85 0.50 0.10;  % 160 km/h
        0.85 0.15 0.15;  % 200 km/h (disarida)
        0.55 0.00 0.00]; % 220 km/h (disarida)

for m = 1:length(v_marks)
    idx = find(v_sweep == v_marks(m), 1);
    p   = poles_sweep(:, idx);
    rho = max(abs(p));
    mk  = 'o';
    if rho >= 1.0, mk = 'x'; end
    plot(real(p), imag(p), mk, 'Color', cols(m, :), 'MarkerFaceColor', cols(m, :), ...
        'MarkerSize', 7.5, 'LineWidth', 1.8, ...
        'DisplayName', sprintf('%d km/h (\\rho = %.4f)', v_marks(m), rho));
end
xlim([-1.2 1.2]); ylim([-1.2 1.2]);
xlabel('Real Axis, Re(z)', 'FontWeight', 'bold');
ylabel('Imaginary Axis, Im(z)', 'FontWeight', 'bold');
title('(a) Unit Circle & Pole Migration (Fixed K_{x,60})', 'FontWeight', 'bold');
legend('Location', 'southwest', 'FontSize', 8.2);

% --- Panel (b): Yakinlastirilmis Gorunum (|z| = 1 Sinirindan Cikis) ---
subplot(1, 2, 2); hold on; grid on; box on;
plot(cos(th), sin(th), 'k--', 'LineWidth', 1.8, 'DisplayName', 'Stability Limit |z| = 1');
plot(real(poles_sweep(:)), imag(poles_sweep(:)), '.', 'Color', [0.7 0.7 0.7], ...
    'MarkerSize', 6, 'HandleVisibility', 'off');

for m = 1:length(v_marks)
    idx = find(v_sweep == v_marks(m), 1);
    p   = poles_sweep(:, idx);
    rho = max(abs(p));
    mk  = 'o';
    if rho >= 1.0, mk = 'x'; end
    plot(real(p), imag(p), mk, 'Color', cols(m, :), 'MarkerFaceColor', cols(m, :), ...
        'MarkerSize', 8.5, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('%d km/h (\\rho = %.4f)', v_marks(m), rho));
end

% Yonu gosteren ok aciklamasi
text(0.955, 0.145, 'v_x artiyor  \rightarrow  |z| > 1', ...
    'FontSize', 9.5, 'FontWeight', 'bold', 'Color', [0.75 0.10 0.10]);

xlim([0.80 1.04]); ylim([-0.18 0.18]);
xlabel('Real Axis, Re(z)', 'FontWeight', 'bold');
ylabel('Imaginary Axis, Im(z)', 'FontWeight', 'bold');
title('(b) Zoomed: Poles Crossing Outside |z| = 1', 'FontWeight', 'bold');
legend('Location', 'southwest', 'FontSize', 8.2);

%% Yerel ZOH Fonksiyonu
function [Ac, Bc] = build_zoh_plant(vx, Cf, Cr, m, Iz, a, b, Ts)
    A = [0, vx, vx, 0;
         0, 0,  0,  1;
         0, 0, 2*(Cf+Cr)/(m*vx),      2*(a*Cf - b*Cr)/(m*vx^2) - 1;
         0, 0, 2*(a*Cf - b*Cr)/Iz,    2*(a^2*Cf + b^2*Cr)/(Iz*vx)];
    B = [0; 0; -2*Cf/(m*vx); -2*a*Cf/Iz];
    C = [1, 0, 0, 0];
    sys_d = c2d(ss(A, B, C, 0), Ts, 'zoh');
    Ac = sys_d.A;
    Bc = sys_d.B;
end