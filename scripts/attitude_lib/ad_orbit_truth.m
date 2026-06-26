function [r_i_m, v_i_mps, C_i_o_vec, n_i, sun_i, omega_o] = ad_orbit_truth(t)
%AD_ORBIT_TRUTH Orbit reference state at time t.
% 输出约定：
%   r_i_m, v_i_mps   惯性系位置/速度
%   C_i_o_vec        C_i<-o 按列展开后的 9x1 向量
%   n_i              惯性系地心方向单位矢量
%   sun_i            惯性系太阳方向单位矢量
%   omega_o          椭圆轨道瞬时轨道角速度标量 h/r^2

cfg = ad_config();

% 由轨道根数递推当前惯性系位置和速度。
[r_i_m, v_i_mps] = orbit_state_eci(t, cfg);

% 根据 r、v 构造轨道坐标系到惯性系的方向余弦矩阵 C_i<-o。
% 若后续需要 C_o<-i，直接取 C_i_o 的转置。
C_i_o = orbit_frame_dcm(r_i_m, v_i_mps);

% 轨道系 +Z 取地心方向，因此转到惯性系后得到 n_i。
n_i = C_i_o * [0; 0; 1];
sun_i = cfg.sun_i(:);

% 椭圆轨道瞬时角速度 omega = h/r^2，供姿态真值模块使用。
omega_o = norm(cross(r_i_m, v_i_mps)) / norm(r_i_m)^2;
C_i_o_vec = C_i_o(:);
end

function [r_i, v_i] = orbit_state_eci(t, cfg)
%ORBIT_STATE_ECI Propagate a Keplerian orbit in the inertial frame.

rp = cfg.earthRadius + cfg.perigeeAltitude;
ra = cfg.earthRadius + cfg.apogeeAltitude;
a = 0.5 * (rp + ra);
ecc = (ra - rp) / (ra + rp);
p = a * (1 - ecc^2);
n = sqrt(cfg.mu / a^3);

% 先用开普勒方程从初始真近点角推进到当前真近点角。
f0 = cfg.trueAnomaly0;
E0 = 2 * atan2(sqrt(1 - ecc) * sin(f0/2), sqrt(1 + ecc) * cos(f0/2));
M0 = E0 - ecc * sin(E0);
M = M0 + n * t;
E = solve_kepler(M, ecc);
f = 2 * atan2(sqrt(1 + ecc) * sin(E/2), sqrt(1 - ecc) * cos(E/2));

r = p / (1 + ecc * cos(f));
r_pf = [r*cos(f); r*sin(f); 0];
v_pf = sqrt(cfg.mu / p) * [-sin(f); ecc + cos(f); 0];

% 从近焦点坐标系旋转到惯性系。
C_i_p = rot3(cfg.raan) * rot1(cfg.inclination) * rot3(cfg.argPerigee);
r_i = C_i_p * r_pf;
v_i = C_i_p * v_pf;
end

function E = solve_kepler(M, ecc)
%SOLVE_KEPLER Solve M = E - e*sin(E) with Newton iteration.
M = mod(M + pi, 2*pi) - pi;
E = M;
for k = 1:12
    E = E - (E - ecc*sin(E) - M) / (1 - ecc*cos(E));
end
end

function C_i_o = orbit_frame_dcm(r_i, v_i)
%ORBIT_FRAME_DCM Build the orbit frame defined in README.
% +Z 指向地心，+Y 与轨道角动量反向，+X 由右手系确定。
z_o_i = -r_i / norm(r_i);
h_i = cross(r_i, v_i);
y_o_i = -h_i / norm(h_i);
x_o_i = cross(y_o_i, z_o_i);
x_o_i = x_o_i / norm(x_o_i);
C_i_o = [x_o_i, y_o_i, z_o_i];
end

function R = rot1(a)
%ROT1 Rotation about x axis.
R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = rot3(a)
%ROT3 Rotation about z axis.
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end
