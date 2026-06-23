function [q_est, P_diag, mode_flags] = ad_filter_step(t, omega_gyro_b, q_star, valid_star, q_sun_earth, valid_sun_earth, enable_star, enable_sun_earth)
%AD_FILTER_STEP Error-state Kalman filter with quaternion nominal attitude.
% 本函数实现 README 中的误差状态卡尔曼滤波：
%   - 名义状态：惯性系相对本体系的姿态四元数 q_i<-b
%   - 误差状态：三维小姿态误差 delta_theta
%   - 预测：每 0.02 s 使用陀螺角速度递推
%   - 更新：每 0.10 s 使用星敏或太阳-地球 TRIAD 绝对姿态测量校正
%
% mode_flags = [starUsed; sunEarthUsed; valid_star; valid_sun_earth]，
% 用于日志记录当前步是否实际使用了对应量测。

% 使用 persistent 保存滤波器跨 Simulink 时间步的内部状态。
persistent q P lastIdx initialized

cfg = ad_config();
idx = round(t / cfg.dtGyro);
starUsed = 0;
sunEarthUsed = 0;

% 仿真开始或滤波器被重置后，优先用有效的绝对姿态测量初始化。
if isempty(initialized) || idx == 0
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

% Simulink 在某些情况下可能同一时间步调用多次 MATLAB Function。
% lastIdx 用于保证每个离散时间步只执行一次滤波递推。
if idx > lastIdx
    % 姿态预测：用陀螺角速度构造右乘增量四元数。
    dq = ad_small_angle_quat(omega_gyro_b(:) * cfg.dtGyro);
    q = ad_quat_multiply(q, dq);

    % 协方差预测：F = I - [omega]x * dt，对应右乘小角度误差模型。
    F = eye(3) - ad_skew(omega_gyro_b(:)) * cfg.dtGyro;
    P = F * P * F.' + cfg.processNoise;

    % 低频量测更新：measStepRatio = 0.10 / 0.02 = 5。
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

% 输出当前名义姿态、协方差对角线和模式标志。
q_est = q;
P_diag = diag(P);
mode_flags = [starUsed; sunEarthUsed; valid_star; valid_sun_earth];
end

function [q, P] = absolute_attitude_update(q, P, q_meas, R)
%ABSOLUTE_ATTITUDE_UPDATE Apply one absolute attitude Kalman update.
% q_meas 可以来自星敏 TRIAD，也可以来自太阳-地球 TRIAD。

% 右乘误差定义下，量测残差四元数为 inv(q_hat) * q_meas。
dq_z = ad_quat_multiply(ad_quat_conj(q), q_meas);
if dq_z(1) < 0
    % 四元数 q 和 -q 表示同一姿态，强制标量部非负以避免残差跳变。
    dq_z = -dq_z;
end

% 小角度近似：delta_theta ~= 2 * delta_q_vector。
z = 2 * dq_z(2:4);

% 绝对姿态量测直接观测三维小姿态误差，因此 H = I。
H = eye(3);
S = H * P * H.' + R;
K = P * H.' / S;
dtheta = K * z;

% Joseph 形式协方差更新，数值上比 P=(I-KH)P 更稳健。
I = eye(3);
P = (I - K*H) * P * (I - K*H).' + K * R * K.';

% 将估计出的小姿态误差注入名义四元数，误差状态随即隐式重置为零。
q = ad_quat_multiply(q, ad_small_angle_quat(dtheta));
end
