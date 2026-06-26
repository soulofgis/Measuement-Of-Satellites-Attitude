function [q_true, omega_true_b, eul_true_ob_deg] = ad_attitude_dynamics_truth(t, C_i_o_vec, omega_o, T_total_b)
%AD_ATTITUDE_DYNAMICS_TRUTH Disturbance-driven rigid-body truth attitude.
% q_true 表示 q_i<-b，omega_true_b 表示 omega_ib^b。
% 该函数使用 persistent 保存真值状态，因此每个 Simulink 时间步只推进一次。
% 输入 T_total_b 是上一拍合成扰动力矩，用 Unit Delay 打断代数环。

persistent q omega lastIdx initialized

cfg = ad_config();
idx = round(t / cfg.dtGyro);
C_i_o = reshape(C_i_o_vec, 3, 3);

if isempty(initialized) || idx == 0
    eul0 = deg2rad(cfg.truthInitialEulerObDeg(:));
    % 初始姿态先定义为本体系相对轨道系 C_o<-b，再乘当前 C_i<-o 得到 C_i<-b。
    C_o_b0 = ad_eul321_to_dcm(eul0);
    C_i_b0 = C_i_o * C_o_b0;
    q = ad_dcm_to_quat(C_i_b0);

    % 初始相对轨道系角速度为配置值；轨道系自身相对惯性系的角速度也要折算进 omega_ib^b。
    omega_io_o = [0; -omega_o; 0];
    omega = C_o_b0.' * omega_io_o + cfg.truthInitialOmegaObB(:);
    lastIdx = idx;
    initialized = true;
elseif idx > lastIdx
    dt = cfg.dtGyro;
    I = cfg.bodyInertia;
    T = T_total_b(:);

    % 刚体欧拉方程：I*omega_dot + omega x (I*omega) = T。
    omegaDot = I \ (T - cross(omega, I * omega));
    omega = omega + dt * omegaDot;

    % 用小角度增量四元数右乘更新 q_i<-b，并在输出前归一化抑制数值漂移。
    dq = ad_small_angle_quat(omega * dt);
    q = ad_quat_multiply(q, dq);
    lastIdx = idx;
end

q_true = ad_quat_normalize(q);
omega_true_b = omega;

% 输出对地姿态欧拉角时，需要把惯性姿态转换回轨道系：C_o<-b = C_o<-i * C_i<-b。
C_i_b = ad_quat_to_dcm(q_true);
C_o_b = C_i_o.' * C_i_b;
eul_true_ob_deg = rad2deg(ad_dcm_to_eul321(C_o_b));
end
