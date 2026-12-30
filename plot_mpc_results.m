%% plot_mpc_results.m
% Simulink 'out' degiskeninden MPC performans grafikleri
% Kullanim: init_mpc_baseline -> sim('model') -> plot_mpc_results
% NOT: Bu script 'clear' YAPMAZ (out workspace'te kalmali).

%% 0. Secenekler
% Konum grafiklerini (X, Y) durum subplot figurune ekle?
%   false : Sadece psi, beta, r, delta_f (2x2)
%   true  : Ustune v_x(t) ve Y(t) & Y_ref(t) eklenir (3x2)
% Workspace'te onceden tanimliysa o deger kullanilir.
if ~exist('show_pos_subplot', 'var'), show_pos_subplot = true;  end
% Ayri X-Y harita figurunu de ciz?
if ~exist('show_xy_map', 'var'),      show_xy_map      = true;  end

if ~exist('out', 'var')
    error('Workspace''te ''out'' degiskeni yok. Once modeli simule edin.');
end

%% 1. Verileri Cek (Timeseries -> vektor, ortak zaman eksenine)
t     = out.x_m.Time;
syncd = @(ts) interp1(ts.Time, squeeze(ts.Data), t, 'linear', 'extrap');

X_sim   = squeeze(out.x_m.Data);
Y_sim   = syncd(out.y_m);
psi     = syncd(out.yaw_rad);
beta    = syncd(out.beta_rad);
r       = syncd(out.r_rad_s);
delta_f = syncd(out.delta_f_rad);
Y_ref   = syncd(out.y_ref_m);
v_x     = syncd(out.v_x_m_s);

%% 2. Performans Metrikleri
e_y      = Y_ref - Y_sim;
rms_ey   = sqrt(mean(e_y.^2));
max_ey   = max(abs(e_y));
fprintf('--- MPC Performansi ---\n');
fprintf('RMS yanal hata   : %.4f m\n', rms_ey);
fprintf('Maks yanal hata  : %.4f m\n', max_ey);
fprintf('Maks |delta_f|   : %.3f deg\n', rad2deg(max(abs(delta_f))));
fprintf('Maks |beta|      : %.3f deg\n', rad2deg(max(abs(beta))));
fprintf('Maks |r|         : %.3f deg/s\n', rad2deg(max(abs(r))));

%% 3. Figur 1: X-Y Harita (Referans vs Arac)
if show_xy_map
    figure('Name', 'Arac Yorungesi (X-Y)', 'Color', 'w');
    hold on; grid on; box on;
    if exist('X_road', 'var') && exist('Y_road', 'var')
        plot(X_road, Y_road, 'k-', 'LineWidth', 2, 'DisplayName', 'Referans yol');
    else
        plot(X_sim, Y_ref, 'k-', 'LineWidth', 2, 'DisplayName', 'Referans yol');
    end
    plot(X_sim, Y_sim, 'r--', 'LineWidth', 1.8, 'DisplayName', 'MPC cikisi');
    hold off;
    xlabel('X [m]'); ylabel('Y [m]');
    title(sprintf('Arac Yorungesi  (RMS e_y = %.3f m, maks |e_y| = %.3f m)', rms_ey, max_ey));
    legend('Location', 'best');
    xlim([min(X_sim) max(X_sim)]);
end

%% 4. Figur 2: Zamana Bagli Konum, Durumlar ve Kontrol Girisi
figure('Name', 'MPC Durumlari ve Giris', 'Color', 'w');

if show_pos_subplot
    nR = 3; k0 = 2;   % 3x2: ilk satir konumlar
else
    nR = 2; k0 = 0;   % 2x2: sadece durumlar
end
ax = gobjects(0);

if show_pos_subplot
    ax(end+1) = subplot(nR,2,1);
    plot(t, v_x * 3.6, 'b-', 'LineWidth', 1.5); grid on;
    ylabel('v_x [km/h]'); xlabel('Zaman [s]'); title('Boylamasina hiz v_x');

    ax(end+1) = subplot(nR,2,2);
    plot(t, Y_ref, 'k-', 'LineWidth', 2); hold on;
    plot(t, Y_sim, 'r--', 'LineWidth', 1.5); hold off; grid on;
    ylabel('Y [m]'); xlabel('Zaman [s]'); title('Yanal konum Y');
    legend('Y_{ref}', 'Y', 'Location', 'best');
end

ax(end+1) = subplot(nR,2,k0+1);
plot(t, rad2deg(psi), 'b-', 'LineWidth', 1.5); grid on;
ylabel('\psi [deg]'); xlabel('Zaman [s]'); title('Yaw acisi \psi');

ax(end+1) = subplot(nR,2,k0+2);
plot(t, rad2deg(beta), 'b-', 'LineWidth', 1.5); grid on;
ylabel('\beta [deg]'); xlabel('Zaman [s]'); title('Yanal kayma acisi \beta');

ax(end+1) = subplot(nR,2,k0+3);
plot(t, rad2deg(r), 'b-', 'LineWidth', 1.5); grid on;
ylabel('r [deg/s]'); xlabel('Zaman [s]'); title('Yaw orani r');

ax(end+1) = subplot(nR,2,k0+4);
plot(t, rad2deg(delta_f), 'r-', 'LineWidth', 1.5); grid on;
ylabel('\delta_f [deg]'); xlabel('Zaman [s]'); title('On tekerlek direksiyon acisi \delta_f');

linkaxes(ax, 'x');
xlim(ax(1), [t(1) t(end)]);
