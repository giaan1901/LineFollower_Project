%% =========================================================================
%  IDENTIFY_MOTOR_TF.M
%  Nhan dang ham truyen dong co DC (JGB37-520 + XY-160D + STM32F411 BlackPill)
%  tu du lieu Multistep Response (response.csv xuat boi Tools/motor_lab/autorun.py)
%
%  Yeu cau MATLAB: System Identification Toolbox (iddata, tfest, procest, compare)
%  Cach dung:
%    1) Chay thu nghiem multistep de xuat CSV:
%         python Tools/motor_lab/autorun.py --mode multistep --stage-ms 2000 --left-cpr 3960 --right-cpr 3960
%    2) Chay file nay trong MATLAB (tu dong lay response.csv moi nhat trong motor_captures/
%       hoac chon file bang hop thoai).
%% =========================================================================

clear; clc; close all;

%% 1. CAU HINH NGUOI DUNG
csv_path = '';                  % De trong de tu dong tim CSV moi nhat hoac mo hop thoai
CPR_LEFT  = 3960;               % JGB37-520: 11 PPR * 90:1 * 4 (TI12 x4)
CPR_RIGHT = 3960;

% Don vi dau ra cho ham truyen:
%   'counts_s' : xung encoder / giay  (khop truc tiep voi app_line_follower.c)
%   'rpm'      : vong / phut
%   'rad_s'    : rad / giay
OUTPUT_UNIT = 'counts_s';

% Thu nghiem gop mau (pulse-binning) de so sanh tan so lay mau:
%   1 -> Ts = 10 ms (fs = 100 Hz, goc tu STM32)
%   2 -> Ts = 20 ms (fs =  50 Hz, giam 2x nhieu luong tu hoa encoder)
%   4 -> Ts = 40 ms (fs =  25 Hz, tham khao)
BIN_FACTORS = [1, 2];

% Bo doan dung tu do (coast) o cuoi khi PWM ve 0 (BAT BUOC de Fit% cao
% vi XY-160D tha noi H-bridge khi duty = 0, hang so thoi gian khac luc co dien)
EXCLUDE_STOP_COAST = true;

% Neu true: kiem tra them vung tuyen tinh co dien (bo doan deadzone 0->40% ban dau)
% bang cach loai bo diem lam viec (detrend) de danh gia do khop dong hoc thuan tuy
EVALUATE_LINEAR_OPERATING_REGION = true;

%% 2. DOC FILE CSV
if isempty(csv_path)
    % Tu dong tim motor_captures/*/response.csv moi nhat
    script_dir = fileparts(mfilename('fullpath'));
    project_root = fileparts(script_dir);
    candidates = dir(fullfile(project_root, 'motor_captures', '*', 'response.csv'));
    if ~isempty(candidates)
        [~, newest_idx] = max([candidates.datenum]);
        csv_path = fullfile(candidates(newest_idx).folder, candidates(newest_idx).name);
        fprintf('Tu dong chon file CSV moi nhat:\n  %s\n\n', csv_path);
    else
        [fname, fpath] = uigetfile('*.csv', 'Chon file response.csv tu Motor Lab');
        if isequal(fname, 0)
            error('Chua chon file CSV.');
        end
        csv_path = fullfile(fpath, fname);
    end
end

T = readtable(csv_path);
fprintf('Da doc %d mau tu %s\n', height(T), csv_path);

% Kiem tra tinh deu cua chu ky lay mau dt_ms
dt_ms_raw = T.dt_ms;
Ts_raw_ms = median(dt_ms_raw);
Ts_raw = Ts_raw_ms / 1000;
late_count = sum(dt_ms_raw ~= Ts_raw_ms);
fprintf('Chu ky lay mau goc: Ts = %.1f ms (fs = %.1f Hz), so mau tre (jitter): %d\n\n', ...
        Ts_raw_ms, 1/Ts_raw, late_count);
if late_count > 0
    warning('Co %d mau bi lech dt_ms (max = %.1f ms). Nen do lai neu jitter nhieu.', ...
            late_count, max(dt_ms_raw));
end

%% 3. NHAN DANG CHO TUNG DONG CO (TRAI & PHAI)
motors = struct( ...
    'name',   {'LEFT (TIM1)', 'RIGHT (TIM4)'}, ...
    'pwm',    {T.left_pwm,    T.right_pwm}, ...
    'delta',  {T.left_delta,  T.right_delta}, ...
    'cpr',    {CPR_LEFT,      CPR_RIGHT} ...
);

opt_tf = tfestOptions('Focus', 'simulation', 'InitMethod', 'all');
opt_pr = procestOptions('Focus', 'simulation');

best_summary = struct([]);

for m = 1:2
    fprintf('========================================================================\n');
    fprintf(' DONG CO: %s\n', motors(m).name);
    fprintf('========================================================================\n');

    u_raw = double(motors(m).pwm(:));
    d_raw = double(motors(m).delta(:));
    dt_s  = double(dt_ms_raw(:)) / 1000;

    % Cat bo doan coast (0% PWM o cuoi)
    active_idx = find(abs(u_raw) > 1e-6);
    if isempty(active_idx)
        warning('Dong co %s khong co tin hieu PWM!', motors(m).name);
        continue;
    end
    first_active = active_idx(1);
    last_active  = active_idx(end);

    if EXCLUDE_STOP_COAST
        keep_end = last_active;
    else
        keep_end = length(u_raw);
    end

    u_seg  = u_raw(1:keep_end);
    d_seg  = d_raw(1:keep_end);
    dt_seg = dt_s(1:keep_end);

    % Tu dong nhan dien dau encoder (Left TIM1 thuong = -1, Right TIM4 = +1)
    y_active_cps = d_seg(first_active:last_active) ./ dt_seg(first_active:last_active);
    enc_sign = sign(mean(y_active_cps));
    if enc_sign == 0, enc_sign = 1; end
    d_seg = enc_sign * d_seg;

    % He so quy doi don vi dau ra
    switch lower(OUTPUT_UNIT)
        case 'counts_s'
            unit_scale = 1.0;
            unit_label = 'counts/s';
        case 'rpm'
            unit_scale = 60.0 / motors(m).cpr;
            unit_label = 'RPM';
        case 'rad_s'
            unit_scale = 2.0 * pi / motors(m).cpr;
            unit_label = 'rad/s';
        otherwise
            error('OUTPUT_UNIT khong hop le: %s', OUTPUT_UNIT);
    end

    fprintf('Dau encoder phat hien (encoder_sign): %+d | Don vi: %s\n', enc_sign, unit_label);
    fprintf('%-8s | %-12s | %-10s | %-10s | %-10s | %-8s\n', ...
            'fs (Hz)', 'Mo hinh', 'Fit (%)', 'K', 'tau (s)', 'Td (s)');
    fprintf('------------------------------------------------------------------------\n');

    best_fit = -Inf;
    best_entry = struct();

    for b_idx = 1:length(BIN_FACTORS)
        M = BIN_FACTORS(b_idx);
        n_bins = floor(length(u_seg) / M);

        % Gop chinh xac M mau lien tiep (cong don xung encoder -> khong mat xung)
        u_mat  = reshape(u_seg(1:n_bins*M),  M, n_bins);
        d_mat  = reshape(d_seg(1:n_bins*M),  M, n_bins);
        dt_mat = reshape(dt_seg(1:n_bins*M), M, n_bins);

        u_bin  = mean(u_mat, 1)';
        dt_bin = sum(dt_mat, 1)';
        y_bin  = (sum(d_mat, 1)' ./ dt_bin) * unit_scale;
        Ts_bin = M * Ts_raw;
        fs_bin = 1 / Ts_bin;

        % Can chinh nhan qua (Causal alignment):
        % Trong firmware, dong k chua PWM ap dat trong [t_{k-1}, t_k] va
        % toc do trung binh tren [t_{k-1}, t_k]. Do do dich u len 1 mau de
        % u_id(k) la lenh dat tai t_k tac dong len y_id(k+1).
        u_id = u_bin(2:end);
        y_id = y_bin(1:end-1);

        z = iddata(y_id, u_id, Ts_bin);
        z.TimeUnit   = 'seconds';
        z.InputName  = 'PWM';
        z.InputUnit  = 'fraction';
        z.OutputName = 'Speed';
        z.OutputUnit = unit_label;

        % --- Mo hinh 1: Bac 1 chuan G(s) = K / (tau*s + 1) ---
        sys_p1 = tfest(z, 1, 0, opt_tf);
        [~, fit_p1, ~] = compare(z, sys_p1);
        K1   = sys_p1.Numerator(end) / sys_p1.Denominator(end);
        tau1 = sys_p1.Denominator(1) / sys_p1.Denominator(end);
        fprintf('%-8.1f | %-12s | %8.2f %% | %10.4f | %10.5f | %8s\n', ...
                fs_bin, '1st-order', fit_p1, K1, tau1, '-');

        % --- Mo hinh 2: Bac 1 + tre van chuyen G(s) = K*exp(-Td*s)/(tau*s + 1) ---
        sys_p1d = procest(z, 'P1D', opt_pr);
        [~, fit_p1d, ~] = compare(z, sys_p1d);
        fprintf('%-8.1f | %-12s | %8.2f %% | %10.4f | %10.5f | %8.4f\n', ...
                fs_bin, 'P1D (delay)', fit_p1d, sys_p1d.Kp, sys_p1d.Tp1, sys_p1d.Td);

        % --- Mo hinh 3: Bac 2 khong zero G(s) = b0 / (s^2 + a1*s + a0) ---
        sys_p2 = tfest(z, 2, 0, opt_tf);
        [~, fit_p2, ~] = compare(z, sys_p2);
        K2 = sys_p2.Numerator(end) / sys_p2.Denominator(end);
        fprintf('%-8.1f | %-12s | %8.2f %% | %10.4f | %10s | %8s\n', ...
                fs_bin, '2nd-order', fit_p2, K2, '2 poles', '-');

        % Luu lai mo hinh co Fit% cao nhat
        models_here = {
            struct('label', '1st-order',   'sys', sys_p1,  'fit', fit_p1,  'K', K1,          'tau', tau1,        'Td', 0,          'z', z, 'fs', fs_bin, 'Ts', Ts_bin, 'sys_p1', sys_p1, 'K1', K1, 'tau1', tau1), ...
            struct('label', 'P1D (delay)', 'sys', sys_p1d, 'fit', fit_p1d, 'K', sys_p1d.Kp,  'tau', sys_p1d.Tp1, 'Td', sys_p1d.Td, 'z', z, 'fs', fs_bin, 'Ts', Ts_bin, 'sys_p1', sys_p1, 'K1', K1, 'tau1', tau1), ...
            struct('label', '2nd-order',   'sys', sys_p2,  'fit', fit_p2,  'K', K2,          'tau', NaN,         'Td', 0,          'z', z, 'fs', fs_bin, 'Ts', Ts_bin, 'sys_p1', sys_p1, 'K1', K1, 'tau1', tau1)
        };
        for k = 1:numel(models_here)
            if models_here{k}.fit > best_fit
                best_fit = models_here{k}.fit;
                best_entry = models_here{k};
            end
        end

        % Tuy chon: danh gia rieng vung co dien (bo qua deadzone khoi dong 0->40%)
        if EVALUATE_LINEAR_OPERATING_REGION
            % Chi lay tu nua sau bac 1 (da qua giai doan deadzone/khoi dong) den cuoi
            idx_lin_start = ceil(first_active / M) + round(0.5 / Ts_bin);
            if idx_lin_start < length(u_id) - 50
                z_lin = iddata(y_id(idx_lin_start:end), u_id(idx_lin_start:end), Ts_bin);
                z_lin_dt = detrend(z_lin, 0); % Loai bo offset tinh (deadzone/ma sat Coulomb)
                sys_lin = tfest(z_lin_dt, 1, 0, opt_tf);
                [~, fit_lin, ~] = compare(z_lin_dt, sys_lin);
                K_lin   = sys_lin.Numerator(end) / sys_lin.Denominator(end);
                tau_lin = sys_lin.Denominator(1) / sys_lin.Denominator(end);
                fprintf('%-8.1f | %-12s | %8.2f %% | %10.4f | %10.5f | %8s  (bo deadzone)\n', ...
                        fs_bin, '1st-detrend', fit_lin, K_lin, tau_lin, '-');
            end
        end
    end

    fprintf('\n>>> KET QUA TOT NHAT (%s): %s tai fs = %.0f Hz -> Fit = %.2f %%\n', ...
            motors(m).name, best_entry.label, best_entry.fs, best_entry.fit);
    disp('Ham truyen lien tuc G(s) tot nhat:');
    disp(tf(best_entry.sys));

    disp('Ham truyen roi rac G(z) tai chu ky dieu khien Ts_ctrl = 10 ms (ZOH):');
    Gz_10ms = c2d(tf(best_entry.sys), 0.010, 'zoh');
    disp(Gz_10ms);

    % In thong so cho App/app_line_follower.c (tu mo hinh bac 1 tai fs tot nhat)
    if strcmpi(OUTPUT_UNIT, 'counts_s')
        K_cps = best_entry.K1;
    elseif strcmpi(OUTPUT_UNIT, 'rpm')
        K_cps = best_entry.K1 * motors(m).cpr / 60.0;
    else
        K_cps = best_entry.K1 * motors(m).cpr / (2.0 * pi);
    end
    fprintf('Thong so cap nhat vao App/app_line_follower.c (wheel_config):\n');
    fprintf('  .encoder_sign = %d,\n', enc_sign);
    fprintf('  .gain_cps_per_pwm_fraction = %.4ff,\n', K_cps);
    fprintf('  .time_constant_s = %.6ff,\n\n', best_entry.tau1);

    best_summary(m).name  = motors(m).name;
    best_summary(m).entry = best_entry;

    % Ve bieu do so sanh dap ung do vs mo hinh
    figure('Name', sprintf('Motor Identification - %s', motors(m).name), 'Color', 'w');
    subplot(2, 1, 1);
    if strcmp(best_entry.label, '1st-order')
        compare(best_entry.z, best_entry.sys);
        legend('Do thuc te', 'Bac 1 chuan', 'Location', 'best');
    else
        compare(best_entry.z, best_entry.sys_p1, best_entry.sys);
        legend('Do thuc te', 'Bac 1 chuan', ['Tot nhat: ' best_entry.label], 'Location', 'best');
    end
    title(sprintf('%s | Best: %s (Fit = %.2f%%, fs = %.0f Hz)', ...
          motors(m).name, best_entry.label, best_entry.fit, best_entry.fs));
    grid on;

    subplot(2, 1, 2);
    t_vec = (0:length(best_entry.z.InputData)-1)' * best_entry.Ts;
    stairs(t_vec, best_entry.z.InputData * 100, 'LineWidth', 1.5);
    xlabel('Thoi gian (s)');
    ylabel('PWM Duty (%)');
    title('Tin hieu kich thich Multistep (da can chinh nhan qua)');
    ylim([-5 90]);
    grid on;
end
