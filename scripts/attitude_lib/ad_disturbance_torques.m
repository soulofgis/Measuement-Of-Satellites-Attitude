function [T_gg_b, T_srp_eq_b, T_aero_b, T_mag_b, aero_chi, rho_atm, B_b] = ad_disturbance_torques(r_i_m, v_i_mps, q_true, sun_i)
%AD_DISTURBANCE_TORQUES Compute raw disturbance torques in body frame.
% q_true is q_i<-b. All output torques are expressed in body frame, unit N*m.
% Switches, total torque summation, and torque norms are handled by Simulink blocks.

cfg = ad_config();

% 当前姿态 q_i<-b 先转成 C_b<-i，所有环境矢量统一转到本体系计算力矩。
C_i_b = ad_quat_to_dcm(q_true);
C_b_i = C_i_b.';

r_i = r_i_m(:);
v_i = v_i_mps(:);
r = norm(r_i);
rhat_i = r_i / r;
rhat_b = C_b_i * rhat_i;

% 四类扰动源分开输出，便于单独开关、绘图和统计。
T_gg_b = gravity_gradient_torque(cfg, r, rhat_b);
T_srp_eq_b = solar_pressure_equivalent_torque(cfg, C_b_i * sun_i(:));
[T_aero_b, aero_chi, rho_atm] = aero_drag_torque(cfg, r_i, v_i, C_b_i);
[T_mag_b, B_b] = magnetic_torque(cfg, r, rhat_i, C_b_i);
end

function T = gravity_gradient_torque(cfg, r, rhat_b)
%GRAVITY_GRADIENT_TORQUE Gravity-gradient torque: 3*mu/r^3*rhat x I*rhat.
% rhat_b must be the radial direction expressed in body frame.

% 重力梯度力矩只依赖地心方向在本体系的分量和惯量矩阵。
I = cfg.bodyInertia;
T = 3 * cfg.mu / r^3 * cross(rhat_b, I * rhat_b);
end

function T = solar_pressure_equivalent_torque(cfg, sun_b)
%SOLAR_PRESSURE_EQUIVALENT_TORQUE Solar pressure torque by equivalent bias model.
% This follows the PPT/report model and does not perform per-surface illumination.

% 输入 sun_b 已经是太阳方向在本体系中的单位矢量。
d = cfg.disturbance;
sun_b = sun_b(:) / norm(sun_b);

P = d.solarPressure;
nu = d.solarReflectivity;
S = d.solarPanelArea;
Kt = 0.5 * P * (1 - nu) * S;  % Tangential equivalent coefficient.
Kn = P * (1 + nu) * S;        % Normal equivalent coefficient.

% Equivalent angle terms from the solar direction projection in body frame.
sinBeta = min(1, abs(sun_b(2)));
cosBeta = sqrt(max(0, 1 - sinBeta^2));
sin2Beta = 2 * sinBeta * cosBeta;

% Phase of the solar projection in the body X-Y plane.
phaseNorm = hypot(sun_b(1), sun_b(2));
if phaseNorm < eps
    c = 1;
    s = 0;
else
    c = sun_b(1) / phaseNorm;
    s = sun_b(2) / phaseNorm;
end

Tox = Kt * d.srpYSum * sin2Beta;
Toy = -Kt * d.srpXSum * sin2Beta;
Tsx = -Kn * d.srpZSum * sinBeta^2 * c;
Tsy = Kn * d.srpZSum * sinBeta^2 * s;
Tsz = Kn * sinBeta^2 * (d.srpXSum * c - d.srpYSum * s);
T = [Tox + Tsx; Toy + Tsy; Tsz];
end

function [T, chi, rho] = aero_drag_torque(cfg, r_i, v_i, C_b_i)
%AERO_DRAG_TORQUE Aerodynamic torque with explicit windward-surface test.
% Back-side surfaces have chi=0 and do not generate force or torque.

d = cfg.disturbance;
h = norm(r_i) - cfg.earthRadius;

% 当前高度 h 通过密度表做对数线性插值，避免高空密度被线性插值放大。
rho = density_log_interp(d.densityAltitude, d.densityValue, h);

% Relative velocity to the rotating atmosphere, then transform to body frame.
vRelI = v_i - cross(d.earthOmega, r_i);
vRelB = C_b_i * vRelI;
speed = norm(vRelB);

[normals, areas, centers] = aero_surfaces(cfg);
chi = zeros(size(areas(:)));
T = zeros(3,1);
if speed < eps
    return;
end

vhat = vRelB / speed;
for k = 1:numel(areas)
    proj = normals(:,k).' * vhat;
    if proj > 0
        % Windward criterion. Drag is opposite to relative flow direction.
        chi(k) = 1;
        F = -0.5 * d.dragCoefficient * rho * areas(k) * proj * speed^2 * vhat;
        T = T + cross(centers(:,k), F);
    end
end
end

function rho = density_log_interp(hGrid, rhoGrid, h)
%DENSITY_LOG_INTERP Log-linear interpolation for exponentially varying density.

h = max(min(h, max(hGrid)), min(hGrid));
logRho = interp1(hGrid(:), log(rhoGrid(:)), h, 'linear');
rho = exp(logRho);
end

function [normals, areas, centers] = aero_surfaces(cfg)
%AERO_SURFACES Equivalent aerodynamic surfaces in body frame.
% Surfaces 1-6 are bus faces; remaining surfaces come from configurable panels.

Lx = cfg.bodySize(1);
Ly = cfg.bodySize(2);
Lz = cfg.bodySize(3);

busNormals = [ 1 -1  0  0  0  0;
               0  0  1 -1  0  0;
               0  0  0  0  1 -1];
busAreas = [Ly*Lz, Ly*Lz, Lx*Lz, Lx*Lz, Lx*Ly, Lx*Ly];
busCenters = [ Lx/2 -Lx/2 0 0 0 0;
               0 0 Ly/2 -Ly/2 0 0;
               0 0 0 0 Lz/2 -Lz/2];

normals = [busNormals, cfg.disturbance.aeroPanelNormalsB];
areas = [busAreas, cfg.disturbance.aeroPanelAreas];
centers = [busCenters, cfg.disturbance.aeroPanelCentersB_m];
end

function [T, B_b] = magnetic_torque(cfg, r, rhat_i, C_b_i)
%MAGNETIC_TORQUE Residual magnetic torque using centered dipole field.
% Magnetic field is computed in inertial frame, transformed to body frame, then m_b x B_b.

% 先用地心偶极子模型得到 B_i，再转换到本体系计算残余磁矩力矩。
d = cfg.disturbance;
mhat = d.magneticDipoleAxisI(:) / norm(d.magneticDipoleAxisI);
B_i = d.magneticEquatorField * (cfg.earthRadius / r)^3 * ...
    (3 * rhat_i * (mhat.' * rhat_i) - mhat);
B_b = C_b_i * B_i;
T = cross(d.residualMagneticMomentB(:), B_b);
end
