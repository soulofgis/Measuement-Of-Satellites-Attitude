function q = ad_quat_multiply(a, b)
%AD_QUAT_MULTIPLY Hamilton product of two quaternions.
% 输入 a、b 均为标量在前的四元数 [q0; qv]。
% 输出 q = a ⊗ b，并在结尾归一化，减少数值积分中的模长漂移。

a = a(:);
b = b(:);

% 标量部：a0*b0 - av dot bv；向量部：a0*bv + b0*av + av cross bv。
q = [a(1)*b(1) - a(2:4)'*b(2:4);
     a(1)*b(2:4) + b(1)*a(2:4) + cross(a(2:4), b(2:4))];
q = ad_quat_normalize(q);
end
