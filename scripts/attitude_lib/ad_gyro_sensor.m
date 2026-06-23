function omega_gyro_b = ad_gyro_sensor(t, omega_true_b)
%AD_GYRO_SENSOR Add deterministic repeatable gyro noise.
% 输入 omega_true_b 是真实角速度 omega_ib^b，单位 rad/s。
% 输出 omega_gyro_b 是加入零均值高斯噪声后的三轴陀螺测量值。

cfg = ad_config();
idx = round(t / cfg.dtGyro);

% 每个时间步使用不同但可复现的随机种子，保证仿真结果可重复。
rng(cfg.randomSeed + 100000 + idx, "twister");
omega_gyro_b = omega_true_b(:) + cfg.sigmaGyro * randn(3, 1);
end
