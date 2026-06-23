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

% 扰动力矩配置开关：
% 1 表示该扰动力矩进入合成力矩，0 表示该项仅输出未加权结果但不进入合成。
cfg.disturbance.enableGravityGradient = 1;
cfg.disturbance.enableSolarPressure = 1;
cfg.disturbance.enableAeroDrag = 1;
cfg.disturbance.enableMagnetic = 1;
cfg.disturbance.srpModel = "equivalentBias";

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

% 地心偶极子磁场和航天器残余磁矩参数。
% magneticDipoleAxisI 在惯性系中给出，residualMagneticMomentB 在本体系中给出。
% 力矩计算时先将磁场 B_i 转到本体系 B_b，再计算 m_b x B_b。
cfg.disturbance.magneticDipoleAxisI = [0; 0; 1];
cfg.disturbance.magneticEquatorField = 3.12e-5;
cfg.disturbance.residualMagneticMomentB = [0.05; -0.03; 0.04];

% 安装矩阵：
% C_b_s 表示从星敏/公共仪器测量坐标系到本体系的方向余弦矩阵。
% 太阳敏感器和地球敏感器当前共用同一个公共仪器坐标系。
cfg.C_b_s = diag([-1 1 -1]);
cfg.C_b_inst = cfg.C_b_s;

% 惯性系参考矢量：
% star1_i、star2_i 是两颗参考星方向；sun_i 是简化太阳方向。
% 这里用 normalize_col 保证输入 TRIAD 前均为单位向量。
cfg.star1_i = normalize_col([0.351; -0.772; 0.530]);
cfg.star2_i = normalize_col([-0.612; -0.224; 0.758]);
cfg.sun_i = normalize_col([1.0; 0.25; 0.10]);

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
