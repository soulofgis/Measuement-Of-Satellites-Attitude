function [q_true, omega_true_b, eul_true_ob_deg] = ad_attitude_dynamics_control_truth(t, C_i_o_vec, omega_o, T_dist_b, hw_b, hwdot_b)
%AD_ATTITUDE_DYNAMICS_CONTROL_TRUTH Rigid-body truth attitude with wheel coupling.
% q_true is q_i<-b, omega_true_b is omega_ib^b.
% Wheel angular momentum and angular momentum rate are expressed in body axes.

persistent q omega lastIdx initialized

cfg = ad_config();
idx = round(t / cfg.dtGyro);
C_i_o = reshape(C_i_o_vec, 3, 3);

if isempty(initialized) || idx == 0
    eul0 = deg2rad(cfg.truthInitialEulerObDeg(:));
    C_o_b0 = ad_eul321_to_dcm(eul0);
    C_i_b0 = C_i_o * C_o_b0;
    q = ad_dcm_to_quat(C_i_b0);

    omega_io_o = [0; -omega_o; 0];
    omega = C_o_b0.' * omega_io_o + cfg.truthInitialOmegaObB(:);
    lastIdx = idx;
    initialized = true;
elseif idx > lastIdx
    dt = cfg.dtGyro;
    I = cfg.bodyInertia;
    T = T_dist_b(:);
    hw = hw_b(:);
    hwdot = hwdot_b(:);

    % Reference-model form:
    % I*w_dot = T_dist - hwdot - w x hw - w x (I*w).
    omegaDot = I \ (T - hwdot - cross(omega, hw) - cross(omega, I * omega));
    omega = omega + dt * omegaDot;

    dq = ad_small_angle_quat(omega * dt);
    q = ad_quat_multiply(q, dq);
    lastIdx = idx;
end

q_true = ad_quat_normalize(q);
omega_true_b = omega;

C_i_b = ad_quat_to_dcm(q_true);
C_o_b = C_i_o.' * C_i_b;
eul_true_ob_deg = rad2deg(ad_dcm_to_eul321(C_o_b));
end
