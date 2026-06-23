function C = ad_quat_to_dcm(q)
%AD_QUAT_TO_DCM Convert quaternion to direction cosine matrix.
% 输入 q = [q0; q1; q2; q3]，标量在前。
% 输出 C 与 q 表示同一姿态，用于 v_ref = C * v_body 这类坐标变换。

q = ad_quat_normalize(q);
q0 = q(1);
qv = q(2:4);
S = ad_skew(qv);

% Rodrigues 四元数形式：
% C = (q0^2 - qv'qv)I + 2 qv qv' + 2 q0 [qv]x。
C = (q0^2 - qv.'*qv) * eye(3) + 2 * (qv*qv.') + 2 * q0 * S;
end
