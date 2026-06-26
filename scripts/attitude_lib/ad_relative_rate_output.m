function [omega_true_ob_b, omega_est_ob_b, omega_true_ob_b_degps, omega_est_ob_b_degps] = ad_relative_rate_output(C_i_o_vec, q_true, q_est, omega_true_b, omega_est_ib_b, omega_o)
%AD_RELATIVE_RATE_OUTPUT Body rate relative to orbit frame, expressed in body axes.

C_i_o = reshape(C_i_o_vec, 3, 3);
C_o_i = C_i_o.';
omega_io_o = [0; -omega_o; 0];

C_o_b_true = C_o_i * ad_quat_to_dcm(q_true);
C_b_o_true = C_o_b_true.';
omega_true_ob_b = omega_true_b(:) - C_b_o_true * omega_io_o;

C_o_b_est = C_o_i * ad_quat_to_dcm(q_est);
C_b_o_est = C_o_b_est.';
omega_est_ob_b = omega_est_ib_b(:) - C_b_o_est * omega_io_o;

omega_true_ob_b_degps = rad2deg(omega_true_ob_b);
omega_est_ob_b_degps = rad2deg(omega_est_ob_b);
end
