function [q_star, valid_star, q_sun_earth, valid_sun_earth] = ad_sensor_triad(t, q_true, n_i, sun_i)
%AD_SENSOR_TRIAD Simulate vector sensors and solve TRIAD attitudes.
% Outputs q_star and q_sun_earth are q_i<-b. Measurements update at dtMeas.

cfg = ad_config();
idx = round(t / cfg.dtGyro);

persistent qStarHold qSunEarthHold
if isempty(qStarHold) || idx == 0
    % 低频敏感器两次更新之间保持上一拍测量结果。
    qStarHold = [1; 0; 0; 0];
    qSunEarthHold = [1; 0; 0; 0];
end

if mod(idx, cfg.measStepRatio) ~= 0
    % 非测量更新时刻只输出保持值，valid=0 表示滤波器不使用该拍更新。
    q_star = qStarHold;
    valid_star = 0;
    q_sun_earth = qSunEarthHold;
    valid_sun_earth = 0;
    return;
end

% q_true 为 q_i<-b，转置后得到 C_b<-i，用于把惯性参考矢量转到本体系。
C_i_b = ad_quat_to_dcm(q_true);
C_b_i = C_i_b.';

% 两个星敏分别使用各自的安装矩阵。
C_star1_b = cfg.C_b_star1.';
C_star2_b = cfg.C_b_star2.';

% 星方向先由惯性系转本体系，再转入对应星敏测量坐标系。
v1_s = C_star1_b * C_b_i * cfg.star1_i;
v2_s = C_star2_b * C_b_i * cfg.star2_i;

% 加入可重复的小角度方向噪声，模拟星敏测量误差。
v1_s = noisy_unit(v1_s, cfg.sigmaStar, cfg.randomSeed + 200000 + idx);
v2_s = noisy_unit(v2_s, cfg.sigmaStar, cfg.randomSeed + 300000 + idx);

% TRIAD 使用本体系观测矢量，因此把噪声测量值转回本体系。
v1_b = cfg.C_b_star1 * v1_s;
v2_b = cfg.C_b_star2 * v2_s;
[C_star, valid_star] = triad_checked(cfg.star1_i, cfg.star2_i, v1_b, v2_b, cfg);
q_star = ad_dcm_to_quat(C_star);

% 太阳敏感器和地球敏感器也分别使用独立安装矩阵。
C_sun_b = cfg.C_b_sun.';
C_earth_b = cfg.C_b_earth.';

% 太阳方向和地心方向按各自安装方向投影到敏感器测量坐标系。
s_sensor = C_sun_b * C_b_i * sun_i(:);
n_sensor = C_earth_b * C_b_i * n_i(:);

% 太阳/地球敏感器精度低于星敏，噪声标准差由配置给出。
s_sensor = noisy_unit(s_sensor, cfg.sigmaSun, cfg.randomSeed + 400000 + idx);
n_sensor = noisy_unit(n_sensor, cfg.sigmaEarth, cfg.randomSeed + 500000 + idx);

% 转回本体系后，用太阳-地球两矢量进行 TRIAD 定姿。
s_b = cfg.C_b_sun * s_sensor;
n_b = cfg.C_b_earth * n_sensor;
[C_se, valid_sun_earth] = triad_checked(sun_i(:), n_i(:), s_b, n_b, cfg);
q_sun_earth = ad_dcm_to_quat(C_se);

% 保存本次低频测量结果，供下一段非更新时刻保持输出。
qStarHold = q_star;
qSunEarthHold = q_sun_earth;
end

function v = noisy_unit(v, sigma, seed)
%NOISY_UNIT Add repeatable small-angle noise to a unit vector.
v = v(:) / norm(v);
rng(seed, "twister");
eta = randn(3, 1);

% 只保留垂直于视线方向的噪声分量，近似表示角度测量误差。
eta = eta - v * (v.' * eta);
if norm(eta) < eps
    eta = null(v.');
    eta = eta(:, 1);
end
v = v + sigma * eta;
v = v / norm(v);
end

function [C_i_b, valid] = triad_checked(r1_i, r2_i, b1, b2, cfg)
%TRIAD_CHECKED Check vector-pair geometry before TRIAD attitude solution.
r1_i = r1_i(:) / norm(r1_i);
r2_i = r2_i(:) / norm(r2_i);
b1 = b1(:) / norm(b1);
b2 = b2(:) / norm(b2);

angleRef = acos(max(-1, min(1, r1_i.' * r2_i)));
angleBody = acos(max(-1, min(1, b1.' * b2)));
crossRef = norm(cross(r1_i, r2_i));
crossBody = norm(cross(b1, b2));

% 夹角不一致或两矢量近共线时，TRIAD 解会不可靠，直接判为无效。
valid = double(abs(angleRef - angleBody) < cfg.thetaGate && ...
    crossRef > cfg.minTriadCross && crossBody > cfg.minTriadCross);

if valid
    C_i_b = triad_dcm(r1_i, r2_i, b1, b2);
else
    C_i_b = eye(3);
end
end

function C_i_b = triad_dcm(r1_i, r2_i, b1, b2)
%TRIAD_DCM Solve C_i<-b from two inertial/body vector correspondences.

% 分别在惯性系和本体系构造正交三基，满足 C_i<-b * T_b = T_i。
t1_i = r1_i / norm(r1_i);
t2_i = cross(r1_i, r2_i);
t2_i = t2_i / norm(t2_i);
t3_i = cross(t1_i, t2_i);

t1_b = b1 / norm(b1);
t2_b = cross(b1, b2);
t2_b = t2_b / norm(t2_b);
t3_b = cross(t1_b, t2_b);

T_i = [t1_i, t2_i, t3_i];
T_b = [t1_b, t2_b, t3_b];
C_i_b = T_i * T_b.';
end
