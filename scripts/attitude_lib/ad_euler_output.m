function [eul_true_ob_deg, eul_est_ob_deg, eul_resid_deg] = ad_euler_output(C_i_o_vec, q_true, q_est)
%AD_EULER_OUTPUT Orbit-frame Euler angles and estimate residuals.
% C_i_o_vec 为按列展开的 C_i<-o。
% q_true 和 q_est 均为 q_i<-b。

% Simulink 中用 9x1 向量传递矩阵，这里恢复为 3x3 DCM。
C_i_o = reshape(C_i_o_vec, 3, 3);
C_o_i = C_i_o.';

% 将真实/估计四元数转成惯性系方向余弦矩阵 C_i<-b。
C_i_b_true = ad_quat_to_dcm(q_true);
C_i_b_est = ad_quat_to_dcm(q_est);

% 输出对地姿态时，需要组合得到 C_o<-b = C_o<-i * C_i<-b。
C_o_b_true = C_o_i * C_i_b_true;
C_o_b_est = C_o_i * C_i_b_est;

% 转换为 3-2-1 欧拉角，并把估计误差包裹到 [-pi, pi]。
eul_true = ad_dcm_to_eul321(C_o_b_true);
eul_est = ad_dcm_to_eul321(C_o_b_est);
eul_resid = ad_wrap_pi(eul_est - eul_true);

% 对外输出角度制，便于绘图和人工检查。
eul_true_ob_deg = rad2deg(eul_true);
eul_est_ob_deg = rad2deg(eul_est);
eul_resid_deg = rad2deg(eul_resid);
end
