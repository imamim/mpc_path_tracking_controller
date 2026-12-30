%% init_mpc_50hz.m
% 50 Hz (Ts = 0.02 s) Analitik MPC + Double Lane Change (Shen et al., 2017)
clear; clc;

%% 1. Arac Parametreleri (Vehicle Body 3DOF Single Track ile Birebir)
m_veh   = 1723;      % Kutle [kg]
Iz_veh  = 4175;      % Yalpalama atalet momenti [kg*m^2]
a_veh   = 1.232;     % CoG - On aks mesafesi [m]
b_veh   = 1.468;     % CoG - Arka aks mesafesi [m]

% Makale isaret konvansiyonu (tekerlek basina C < 0)
Cf_tire = -66900;    % On tekerlek viraj rijitligi [N/rad]
Cr_tire = -62700;    % Arka tekerlek viraj rijitligi [N/rad]

% Simulink blogu 'Lateral' sekmesi (aks basina POZITIF rijitlik)
Cy_f_block = 2 * abs(Cf_tire);  % 133800 N/rad
Cy_r_block = 2 * abs(Cr_tire);  % 125400 N/rad

%% 2. 50 Hz MPC ve Calisma Hizi Parametreleri
vx_ref = 60 / 3.6;  
fs_mpc = 50;         % MPC frekansi [Hz]
Ts     = 1 / fs_mpc; % 0.02 s
P_hor  = 50;         % 1.0 s ongorulu ufuk (50 * 0.02 s)
M_hor  = 10;         % 0.2 s kontrol ufku  (10 * 0.02 s)

%% 3. Duzeltilmis Fark Matrisi Se (49x50) ve 50 Hz Agirlik Matrisleri
Se = eye(P_hor) - diag(ones(P_hor - 1, 1), 1);
Se = Se(1:end-1, :);

Gamma_y = 1.0 * eye(P_hor);
Gamma_u = 3.0 * eye(M_hor);
Gamma_e = 1.5 * eye(P_hor - 1);

Qy = Gamma_y' * Gamma_y;
Qu = Gamma_u' * Gamma_u;
Qe = Se' * (Gamma_e' * Gamma_e) * Se;
%% 6. Yol Merkez Cizgisi Noktalari (Makale Fig. 6a DLC, 0-400 m)
% X_pts  = [0, 150, 165, 175, 185, 195, 220, 230, 240, 250, 265, 400];
% Y_pts  = [0,   0, 0.4, 1.85, 3.3, 3.7, 3.7, 3.3, 1.85, 0.4,   0,   0];
% X_road = 0:1:400;
% Y_road = interp1(X_pts, Y_pts, X_road, 'pchip');

%% 6. Yol Merkez Cizgisi Noktalari (Parametrik C2-Surekli Double Lane Change)
% Makale (Shen et al., 2017, Fig. 6a) DLC profili:
%   ~45 m'de 0 -> 3.7 m serit degisimi, ~25 m sabit, ~45 m'de geri donus
Y_offset = 3.7;      % Serit degistirme genligi [m] (makale: ~3.7 m)
X_max    = 400;      % Toplam yol uzunlugu [m]
dX       = 1.0;      % Harita cozunurlugu [m]

t_start  = 2.0;      % Manevranin basladigi zaman [s] (ilk 2 s duz yol)
L_entry  = 45;       % Giris gecis boyu [m]   (makale: ~150 -> 195 m)
t_hold   = 5.0;      % Sol seritte (Y = Y_offset) duz gidilecek sure [s]
L_hold   = vx_ref * t_hold;  % Sol seritte sabit kalma boyu [m] (60 km/h'de ~83.3 m)
L_exit   = 45;       % Donus gecis boyu [m]   (makale: ~220 -> 265 m)

X_entry  = vx_ref * t_start;           % Giris gecisinin basladigi X [m] (= 2 s * vx)
X_exit   = X_entry + L_entry + L_hold; % Donus gecisinin basladigi X [m]

X_road = 0:dX:X_max;

% 5. derece minimum-jerk gecis (C2-surekli)
s1 = min(max((X_road - X_entry) / L_entry, 0), 1);
s2 = min(max((X_road - X_exit)  / L_exit,  0), 1);

p1 = 10*s1.^3 - 15*s1.^4 + 6*s1.^5;
p2 = 10*s2.^3 - 15*s2.^4 + 6*s2.^5;

Y_road = Y_offset * (p1 - p2);

%% 6b. Referans Yol Gorseli (X-Y)
figure('Name', 'Referans Yol (X-Y)', 'Color', 'w');
plot(X_road, Y_road, 'b-', 'LineWidth', 2); hold on;
xline(X_entry,           'k--', 'Giris basi');
xline(X_entry + L_entry, 'k:',  'Giris sonu');
xline(X_exit,            'r--', 'Donus basi');
xline(X_exit + L_exit,   'r:',  'Donus sonu');
hold off; grid on; box on;
xlabel('X [m]'); ylabel('Y [m]');
title(sprintf('Referans Yol Merkez Cizgisi (Y_{offset} = %.1f m)', Y_offset));
legend('Y_{ref}(X)', 'Location', 'best');
xlim([0 X_max]); ylim([min(Y_road) - 1, max(Y_road) + 1]);

%% Friction
mu_coef = 0.6;

%% 7. Hazirlik Bilgisi
fprintf('50 Hz Online LTV-MPC hazir! Ts=%.3f s, P=%d, M=%d, vx_ref=%.1f km/h, mu=%.1f\n', ...
    Ts, P_hor, M_hor, vx_ref * 3.6, mu_coef);