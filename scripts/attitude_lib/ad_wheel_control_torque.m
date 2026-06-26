function T_ctrl_b = ad_wheel_control_torque(omega_ib_b, hw_b, hwdot_b)
%AD_WHEEL_CONTROL_TORQUE Effective body torque produced by the reaction wheels.

T_ctrl_b = -hwdot_b(:) - cross(omega_ib_b(:), hw_b(:));
end
