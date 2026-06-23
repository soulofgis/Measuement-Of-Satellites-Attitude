function [eul_true_ob_deg, eul_est_ob_deg, eul_resid_deg] = ad_euler_output(C_i_o_vec, q_true, q_est)
%AD_EULER_OUTPUT Orbit-frame Euler angles and estimate residuals.
% C_i_o_vec 是按列展开后的 C_i<-o，即轨道系到惯性系的方向余弦矩阵。
% q_true 和 q_est 均表示 q_i<-b，即本体系到惯性系的真实/估计姿态。
%
% 输出：
%   eul_true_ob_deg  真实本体系相对轨道系欧拉角，单位 deg
%   eul_est_ob_deg   估计本体系相对轨道系欧拉角，单位 deg
%   eul_resid_deg    估计欧拉角 - 真实欧拉角，单位 deg

% Simulink 中以 9x1 向量传递矩阵，这里恢复成 3x3 DCM。
C_i_o = reshape(C_i_o_vec, 3, 3);
C_o_i = C_i_o.';

% 将真实/估计四元数转为惯性系方向余弦矩阵。
C_i_b_true = ad_quat_to_dcm(q_true);
C_i_b_est = ad_quat_to_dcm(q_est);

% 组合得到本体系到轨道系的姿态：C_o<-b = C_o<-i * C_i<-b。
C_o_b_true = C_o_i * C_i_b_true;
C_o_b_est = C_o_i * C_i_b_est;

% 转换成 3-2-1 欧拉角，并将残差包裹到 [-pi, pi]。
eul_true = ad_dcm_to_eul321(C_o_b_true);
eul_est = ad_dcm_to_eul321(C_o_b_est);
eul_resid = ad_wrap_pi(eul_est - eul_true);

% 对外输出使用角度，便于绘图和人工检查。
eul_true_ob_deg = rad2deg(eul_true);
eul_est_ob_deg = rad2deg(eul_est);
eul_resid_deg = rad2deg(eul_resid);
end
