function omega_gyro_b = ad_gyro_sensor(t, omega_true_b)
%AD_GYRO_SENSOR Add deterministic repeatable gyro noise.
% 输入 omega_true_b 为真实惯性角速度 omega_ib^b，单位 rad/s。
% 输出 omega_gyro_b 为三轴陀螺测量值，仍在本体系表达。

cfg = ad_config();
idx = round(t / cfg.dtGyro);

% 每个离散步使用不同但可复现的随机种子，便于重复仿真对比。
rng(cfg.randomSeed + 100000 + idx, "twister");

% 当前模型只加入零均值白噪声，暂不包含零偏漂移和比例因子误差。
omega_gyro_b = omega_true_b(:) + cfg.sigmaGyro * randn(3, 1);
end
