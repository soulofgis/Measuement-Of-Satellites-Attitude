function q = ad_quat_normalize(q)
%AD_QUAT_NORMALIZE Normalize quaternion and enforce a consistent sign.
% q 和 -q 表示同一个姿态。这里强制 q0 >= 0，减少日志和残差中的符号跳变。

q = q(:);
n = norm(q);
if n < eps
    % 防止异常零四元数传播；退回单位姿态。
    q = [1; 0; 0; 0];
else
    q = q / n;
end

if q(1) < 0
    q = -q;
end
end
