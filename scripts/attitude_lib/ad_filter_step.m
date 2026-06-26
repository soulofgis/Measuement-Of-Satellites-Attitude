function [q_est, P_diag, mode_flags] = ad_filter_step(t, omega_gyro_b, q_star, valid_star, q_sun_earth, valid_sun_earth, enable_star, enable_sun_earth)
%AD_FILTER_STEP Error-state Kalman filter with quaternion nominal attitude.
% 名义状态为 q_i<-b，误差状态为三维小姿态误差 delta_theta。
% 高频用陀螺递推；低频用星敏或太阳-地球 TRIAD 结果校正。
% mode_flags = [starUsed; sunEarthUsed; valid_star; valid_sun_earth]。

persistent q P lastIdx initialized

cfg = ad_config();
idx = round(t / cfg.dtGyro);
starUsed = 0;
sunEarthUsed = 0;

if isempty(initialized) || idx == 0
    % 初始时优先使用有效的绝对姿态测量；若无有效测量，则从单位姿态开始。
    if enable_star > 0.5 && valid_star > 0.5
        q = ad_quat_normalize(q_star);
    elseif enable_sun_earth > 0.5 && valid_sun_earth > 0.5
        q = ad_quat_normalize(q_sun_earth);
    else
        q = [1; 0; 0; 0];
    end
    P = cfg.initialP;
    lastIdx = -1;
    initialized = true;
end

if idx > lastIdx
    % 名义四元数预测：用本体系陀螺角速度构造右乘增量四元数。
    dq = ad_small_angle_quat(omega_gyro_b(:) * cfg.dtGyro);
    q = ad_quat_multiply(q, dq);

    % 误差协方差预测：右乘小角度误差模型对应 F = I - [omega]x*dt。
    F = eye(3) - ad_skew(omega_gyro_b(:)) * cfg.dtGyro;
    P = F * P * F.' + cfg.processNoise;

    % 绝对姿态量测只在敏感器更新时刻进入滤波。
    if mod(idx, cfg.measStepRatio) == 0
        if enable_star > 0.5 && valid_star > 0.5
            [q, P] = absolute_attitude_update(q, P, q_star, cfg.sigmaStar^2 * eye(3));
            starUsed = 1;
        end
        if enable_sun_earth > 0.5 && valid_sun_earth > 0.5
            [q, P] = absolute_attitude_update(q, P, q_sun_earth, cfg.sigmaSunEarth^2 * eye(3));
            sunEarthUsed = 1;
        end
    end
    lastIdx = idx;
end

q_est = q;
P_diag = diag(P);
mode_flags = [starUsed; sunEarthUsed; valid_star; valid_sun_earth];
end

function [q, P] = absolute_attitude_update(q, P, q_meas, R)
%ABSOLUTE_ATTITUDE_UPDATE Apply one absolute attitude Kalman update.
% q_meas 可来自星敏 TRIAD，也可来自太阳-地球 TRIAD。

% 右乘误差定义下，量测残差四元数为 inv(q_hat) * q_meas。
dq_z = ad_quat_multiply(ad_quat_conj(q), q_meas);
if dq_z(1) < 0
    % q 和 -q 表示同一姿态，统一符号可避免残差跳变。
    dq_z = -dq_z;
end

% 小角度近似：delta_theta ~= 2 * delta_q_vector。
z = 2 * dq_z(2:4);

% 绝对姿态量测直接观测三维小姿态误差，因此 H = I。
H = eye(3);
S = H * P * H.' + R;
K = P * H.' / S;
dtheta = K * z;

% Joseph 形式更新协方差，数值稳定性优于简单的 (I-KH)P。
I = eye(3);
P = (I - K*H) * P * (I - K*H).' + K * R * K.';

% 将估计到的小姿态误差注入名义四元数，误差状态随后隐式复位为零。
q = ad_quat_multiply(q, ad_small_angle_quat(dtheta));
end
