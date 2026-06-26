function cfg = ad_default_config()
%AD_DEFAULT_CONFIG Default parameters for the attitude determination model.

% 仿真时间设置：
% 陀螺、轨道、扰动力矩和姿态动力学使用 50 Hz，即 0.02 s；
% 姿态敏感器使用 10 Hz，即 0.10 s。
cfg.dtGyro = 0.02;
cfg.dtMeas = 0.10;
cfg.measStepRatio = round(cfg.dtMeas / cfg.dtGyro);
cfg.simStopTime = 300;

% 轨道参数：
% 参考 README 中的 GRACE-FO 近极地小椭圆轨道，长度单位为 m，角度统一转为 rad。
% 这些参数只定义轨道递推的标称环境，不包含姿态控制或轨道控制闭环。
cfg.mu = 3.986004418e14;
cfg.earthRadius = 6378137.0;
cfg.perigeeAltitude = 300e3;
cfg.apogeeAltitude = 500e3;
cfg.inclination = deg2rad(89.0);
cfg.raan = deg2rad(99.6348);
cfg.argPerigee = deg2rad(267.7077);
cfg.trueAnomaly0 = deg2rad(90.0);

% 姿态动力学真值初始条件：
% truthInitialEulerObDeg 是本体系相对轨道系的 3-2-1 欧拉角 [roll; pitch; yaw]。
% truthInitialOmegaObB 是本体系相对轨道系的初始角速度，在本体系下表达。
% 初始角仅作为积分初值；仿真开始后真实姿态由合成扰动力矩驱动演化。
cfg.truthInitialEulerObDeg = [2; 4; 6];
cfg.truthInitialOmegaObB = [0; 0; 0];

% 卫星主体平台和惯量：
% 惯量使用题设等效主惯量。该组惯量用于课程仿真，未强制对应真实均匀刚体。
cfg.bodyInertia = diag([120 300 100]);
cfg.bodySize = [1.2; 1.0; 1.5];

% Attitude control parameters.
% Existing local inertia and initial conditions are kept; the missing
% controller and wheel data are taken from the reference control model.
cfg.control.enable = 1;
cfg.control.useEstimatedFeedback = 0;
cfg.control.targetEulerObDeg = [0; 0; 0];
cfg.control.targetOmegaObDegps = [0; 0; 0];
cfg.control.zeta = 0.75;
cfg.control.omegaN = 0.1333;

I_diag = diag(cfg.bodyInertia);
cfg.control.KpDiag = (cfg.control.omegaN^2) * I_diag;
cfg.control.KdDiag = (2 * cfg.control.zeta * cfg.control.omegaN) * I_diag;
cfg.control.Kp = diag(cfg.control.KpDiag);
cfg.control.Kd = diag(cfg.control.KdDiag);

cfg.control.wheelInstallMatrix = sqrt(3)/3 * [ ...
     1  1 -1 -1; ...
     1  1  1  1; ...
    -1  1  1 -1];
cfg.control.wheelDistribution = sqrt(3)/4 * [ ...
     1  1 -1; ...
     1  1  1; ...
    -1  1  1; ...
    -1  1 -1];
cfg.control.wheelMaxTorque = 0.4;
cfg.control.wheelMaxMomentum = 20;
cfg.control.wheelTimeConstant = 0.008;
cfg.control.wheelInitialMomentum = zeros(4,1);
cfg.control.enableWheelFriction = 0;
cfg.control.wheelCoulombFriction = 4.0e-4;
cfg.control.wheelViscousFriction = 1.3e-8 / 40;
cfg.control.eulerToleranceDeg = 0.02;
cfg.control.settlingTimeRequirement = 80;

% 扰动力矩配置开关：
% 1 表示该扰动力矩进入合成力矩，0 表示该项仅输出未加权结果但不进入合成。
cfg.disturbance.enableGravityGradient = 1;
cfg.disturbance.enableSolarPressure = 1;
cfg.disturbance.enableAeroDrag = 1;
cfg.disturbance.enableMagnetic = 1;
cfg.disturbance.srpModel = "equivalentBias";% 等效偏置模型

% 太阳光压等效偏置模型参数。
% srpXSum/srpYSum/srpZSum 是报告/PPT 等效偏置模型中的几何偏置合量，
% 当前只用于计算等效力矩，不再逐面计算完整光压力。
cfg.disturbance.solarPressure = 4.56e-6;
cfg.disturbance.solarReflectivity = 0.25;
cfg.disturbance.solarPanelArea = 3.0;
cfg.disturbance.srpXSum = 0.2;
cfg.disturbance.srpYSum = 0.2;
cfg.disturbance.srpZSum = 0.1;

% 大气阻力模型参数。
% densityAltitude/densityValue 使用对数插值；超出表格高度时在边界处截断。
cfg.disturbance.dragCoefficient = 2.2;
cfg.disturbance.densityAltitude = [300e3; 400e3; 500e3];
cfg.disturbance.densityValue = [2.58e-11; 3.89e-12; 7.30e-13];
cfg.disturbance.earthOmega = [0; 0; 7.2921159e-5];

% Solar-array aerodynamic equivalent surfaces in body frame.
% Each column is one surface: normals are outward face normals, area is m^2,
% and center is the pressure-center position relative to the spacecraft COM, unit m.
cfg.disturbance.aeroPanelNormalsB = [0  0  0  0;
                                     1 -1  1 -1;
                                     0  0  0  0];
cfg.disturbance.aeroPanelAreas = [3 3 3 3];
cfg.disturbance.aeroPanelCentersB_m = [0     0     0    0;
                                       0     0     0    0;
                                      -1.45 -1.45  1.55 1.55];

% 地心偶极子磁场和航天器残余磁矩参数。
% magneticDipoleAxisI 在惯性系中给出，residualMagneticMomentB 在本体系中给出。
% 力矩计算时先将磁场 B_i 转到本体系 B_b，再计算 m_b x B_b。
cfg.disturbance.magneticDipoleAxisI = [0; 0; 1];
cfg.disturbance.magneticEquatorField = 3.12e-5;
cfg.disturbance.residualMagneticMomentB = [0.5; -0.3; 0.4];

% Sensor installation positions in body frame, unit m.
% These positions are recorded for configuration traceability. The current
% vector-sensor model does not use finite lever-arm/parallax corrections.
cfg.sensor.star1PositionB_m = [-0.6; 0.0; 0.0];
cfg.sensor.star2PositionB_m = [ 0.0; 0.5; 0.0];
cfg.sensor.sunPositionB_m   = [ 0.0;-0.5; 0.0];
cfg.sensor.earthPositionB_m = [ 0.6; 0.0; 0.0];

% Preferred observation directions in body frame.
% Earth vector is biased toward +X/+Z; Sun vector is biased toward -X/+Y/+Z.
cfg.sensor.earthObservationB = normalize_col([ 1; 0; 1]);
cfg.sensor.sunObservationB   = normalize_col([-1; 1; 1]);

% Sensor mounting matrices C_b_sensor map each sensor measurement frame to
% body frame. The sensor +Z axis is treated as the nominal boresight.
cfg.C_b_star1 = diag([-1 1 -1]);
cfg.C_b_star2 = diag([-1 1 -1]);
cfg.C_b_sun = sensor_dcm_from_boresight(cfg.sensor.sunObservationB);
cfg.C_b_earth = sensor_dcm_from_boresight(cfg.sensor.earthObservationB);

% Backward-compatible aliases used by older scripts.
cfg.C_b_s = cfg.C_b_star1;
cfg.C_b_inst = cfg.C_b_sun;

% 惯性系参考矢量：
% star1_i、star2_i 是两颗参考星方向；sun_i 是简化太阳方向。
% 这里用 normalize_col 保证输入 TRIAD 前均为单位向量。
cfg.star1_i = normalize_col([0.351; -0.772; 0.530]);
cfg.star2_i = normalize_col([-0.612; -0.224; 0.758]);
cfg.sun_i = initial_inertial_vector_from_body_direction(cfg, cfg.sensor.sunObservationB);

% 传感器噪声与有效性门限：
% 星敏精度为 10 arcsec；太阳/地球敏感器精度暂取 0.1 deg。
% thetaGate 用于双矢量夹角一致性检查，minTriadCross 用于拒绝近共线矢量。
cfg.sigmaStar = 10 * pi / (180 * 3600);
cfg.sigmaSun = deg2rad(0.1);
cfg.sigmaEarth = deg2rad(0.1);
cfg.sigmaSunEarth = deg2rad(0.15);
cfg.sigmaGyro = deg2rad(0.001 / 3600);
cfg.thetaGate = deg2rad(1.0);
cfg.minTriadCross = 1e-3;

% 误差状态卡尔曼滤波参数：
% 状态为三维小姿态误差，initialP 表示初始 1 deg 姿态不确定度。
% processNoise 由陀螺角速度噪声按单步角增量离散化得到。
cfg.initialP = (deg2rad(1.0)^2) * eye(3);
cfg.processNoise = (cfg.sigmaGyro * cfg.dtGyro)^2 * eye(3);

% 定姿模式开关：
% 1 表示启用，0 表示禁用；两套方案可以单独工作，也可以同时参与滤波更新。
cfg.enableStar = 1;
cfg.enableSunEarth = 1;

% 固定随机种子：
% 保证传感器噪声可复现，便于调参和对比不同方案。
cfg.randomSeed = 20260616;
end

function y = normalize_col(x)
%NORMALIZE_COL Convert an input vector to a unit column vector.
y = x(:) / norm(x);
end

function C_b_s = sensor_dcm_from_boresight(boresight_b)
%SENSOR_DCM_FROM_BORESIGHT Build C_b<-sensor with sensor +Z as boresight.
z_s_b = normalize_col(boresight_b);
ref_b = [0; 0; 1];
if abs(ref_b.' * z_s_b) > 0.95
    ref_b = [0; 1; 0];
end
x_s_b = normalize_col(cross(ref_b, z_s_b));
y_s_b = cross(z_s_b, x_s_b);
C_b_s = [x_s_b, y_s_b, z_s_b];
end

function v_i = initial_inertial_vector_from_body_direction(cfg, v_b)
%INITIAL_INERTIAL_VECTOR_FROM_BODY_DIRECTION Match desired body vector at t=0.
C_i_o0 = initial_orbit_frame_dcm(cfg);
C_o_b0 = local_eul321_to_dcm(deg2rad(cfg.truthInitialEulerObDeg));
C_i_b0 = C_i_o0 * C_o_b0;
v_i = normalize_col(C_i_b0 * normalize_col(v_b));
end

function C_i_o = initial_orbit_frame_dcm(cfg)
%INITIAL_ORBIT_FRAME_DCM Orbit frame C_i<-o at t=0, consistent with ad_orbit_truth.
[r_i, v_i] = initial_orbit_state_eci(cfg);
z_o_i = -r_i / norm(r_i);
h_i = cross(r_i, v_i);
y_o_i = -h_i / norm(h_i);
x_o_i = normalize_col(cross(y_o_i, z_o_i));
C_i_o = [x_o_i, y_o_i, z_o_i];
end

function [r_i, v_i] = initial_orbit_state_eci(cfg)
%INITIAL_ORBIT_STATE_ECI Keplerian state at trueAnomaly0.
rp = cfg.earthRadius + cfg.perigeeAltitude;
ra = cfg.earthRadius + cfg.apogeeAltitude;
a = 0.5 * (rp + ra);
ecc = (ra - rp) / (ra + rp);
p = a * (1 - ecc^2);
f = cfg.trueAnomaly0;
r = p / (1 + ecc * cos(f));
r_pf = [r*cos(f); r*sin(f); 0];
v_pf = sqrt(cfg.mu / p) * [-sin(f); ecc + cos(f); 0];
C_i_p = local_rot3(cfg.raan) * local_rot1(cfg.inclination) * local_rot3(cfg.argPerigee);
r_i = C_i_p * r_pf;
v_i = C_i_p * v_pf;
end

function C = local_eul321_to_dcm(eul)
%LOCAL_EUL321_TO_DCM Body-to-reference 3-2-1 DCM.
phi = eul(1);
theta = eul(2);
psi = eul(3);
Rx = [1 0 0; 0 cos(phi) -sin(phi); 0 sin(phi) cos(phi)];
Ry = [cos(theta) 0 sin(theta); 0 1 0; -sin(theta) 0 cos(theta)];
Rz = [cos(psi) -sin(psi) 0; sin(psi) cos(psi) 0; 0 0 1];
C = Rz * Ry * Rx;
end

function R = local_rot1(a)
%LOCAL_ROT1 Rotation about x axis.
R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = local_rot3(a)
%LOCAL_ROT3 Rotation about z axis.
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end
