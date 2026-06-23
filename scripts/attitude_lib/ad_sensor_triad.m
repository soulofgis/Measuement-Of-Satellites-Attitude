function [q_star, valid_star, q_sun_earth, valid_sun_earth] = ad_sensor_triad(t, q_true, n_i, sun_i)
%AD_SENSOR_TRIAD Simulate vector sensors and run TRIAD attitude solutions.
% 本函数同时完成两套绝对姿态测量：
%   1. 星敏感器：两颗惯性参考星方向 + 星敏测量方向
%   2. 太阳-地球组合：太阳方向 + 地心方向
%
% 输出 q_star 和 q_sun_earth 均为 q_i<-b，valid_* 表示量测是否通过
% 夹角一致性和近共线检查。

cfg = ad_config();
idx = round(t / cfg.dtGyro);

persistent qStarHold qSunEarthHold
if isempty(qStarHold) || idx == 0
    qStarHold = [1; 0; 0; 0];
    qSunEarthHold = [1; 0; 0; 0];
end

if mod(idx, cfg.measStepRatio) ~= 0
    q_star = qStarHold;
    valid_star = 0;
    q_sun_earth = qSunEarthHold;
    valid_sun_earth = 0;
    return;
end

% 真实姿态矩阵：C_i<-b 以及其逆 C_b<-i。
C_i_b = ad_quat_to_dcm(q_true);
C_b_i = C_i_b.';

% 星敏公共测量坐标系和本体系之间的安装矩阵。
C_s_b = cfg.C_b_s.';
C_b_s = cfg.C_b_s;

% 星敏前向仿真：惯性星方向 -> 本体系 -> 星敏测量坐标系。
v1_s = C_s_b * C_b_i * cfg.star1_i;
v2_s = C_s_b * C_b_i * cfg.star2_i;

% 给两个星方向加入垂直于视线方向的小角度噪声。
v1_s = noisy_unit(v1_s, cfg.sigmaStar, cfg.randomSeed + 200000 + idx);
v2_s = noisy_unit(v2_s, cfg.sigmaStar, cfg.randomSeed + 300000 + idx);

% TRIAD 定姿使用本体系中的观测矢量，因此先由星敏系转回本体系。
v1_b = C_b_s * v1_s;
v2_b = C_b_s * v2_s;

[C_star, valid_star] = triad_checked(cfg.star1_i, cfg.star2_i, v1_b, v2_b, cfg);
q_star = ad_dcm_to_quat(C_star);

% 太阳敏感器和地球敏感器共用公共仪器测量坐标系。
C_inst_b = cfg.C_b_inst.';
C_b_inst = cfg.C_b_inst;

% 太阳/地球前向仿真：惯性参考方向 -> 本体系 -> 仪器测量坐标系。
s_inst = C_inst_b * C_b_i * sun_i(:);
n_inst = C_inst_b * C_b_i * n_i(:);
s_inst = noisy_unit(s_inst, cfg.sigmaSun, cfg.randomSeed + 400000 + idx);
n_inst = noisy_unit(n_inst, cfg.sigmaEarth, cfg.randomSeed + 500000 + idx);

% TRIAD 仍使用本体系观测矢量。
s_b = C_b_inst * s_inst;
n_b = C_b_inst * n_inst;

[C_se, valid_sun_earth] = triad_checked(sun_i(:), n_i(:), s_b, n_b, cfg);
q_sun_earth = ad_dcm_to_quat(C_se);
qStarHold = q_star;
qSunEarthHold = q_sun_earth;
end

function v = noisy_unit(v, sigma, seed)
%NOISY_UNIT Add repeatable small-angle noise to a unit vector.
% 噪声先投影到垂直于 v 的平面，再归一化，近似模拟方向测量角误差。

v = v(:) / norm(v);
rng(seed, "twister");
eta = randn(3, 1);
eta = eta - v * (v.' * eta);
if norm(eta) < eps
    % 极少数情况下随机噪声与 v 平行，改用任意正交方向。
    eta = null(v.');
    eta = eta(:, 1);
end
v = v + sigma * eta;
v = v / norm(v);
end

function [C_i_b, valid] = triad_checked(r1_i, r2_i, b1, b2, cfg)
%TRIAD_CHECKED Check vector-pair consistency before TRIAD attitude solution.
% r1_i/r2_i 是惯性系参考矢量；b1/b2 是本体系测量矢量。

r1_i = r1_i(:) / norm(r1_i);
r2_i = r2_i(:) / norm(r2_i);
b1 = b1(:) / norm(b1);
b2 = b2(:) / norm(b2);

% 检查惯性矢量夹角和测量矢量夹角是否一致。
angleRef = acos(max(-1, min(1, r1_i.' * r2_i)));
angleBody = acos(max(-1, min(1, b1.' * b2)));

% 检查两矢量是否接近平行或反平行，避免 TRIAD 病态。
crossRef = norm(cross(r1_i, r2_i));
crossBody = norm(cross(b1, b2));
valid = double(abs(angleRef - angleBody) < cfg.thetaGate && ...
    crossRef > cfg.minTriadCross && crossBody > cfg.minTriadCross);

if valid
    C_i_b = triad_dcm(r1_i, r2_i, b1, b2);
else
    % 无效测量返回单位阵；调用方会用 valid 标志拒绝本次更新。
    C_i_b = eye(3);
end
end

function C_i_b = triad_dcm(r1_i, r2_i, b1, b2)
%TRIAD_DCM Solve C_i<-b from two vector correspondences.
% T_i 和 T_b 分别是惯性系和本体系下由两矢量构造的正交三基。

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

% 满足 C_i<-b * T_b = T_i，因此 C_i<-b = T_i * T_b'。
C_i_b = T_i * T_b.';
end
