function q = ad_quat_conj(qIn)
%AD_QUAT_CONJ Quaternion conjugate.
% 输入/输出四元数均采用 [q0; q1; q2; q3]，标量在前。
% 对单位四元数而言，共轭等价于逆四元数。

qIn = qIn(:);
q = [qIn(1); -qIn(2:4)];
end
