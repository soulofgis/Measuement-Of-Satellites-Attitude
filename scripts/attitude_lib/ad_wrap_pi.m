function a = ad_wrap_pi(a)
%AD_WRAP_PI Wrap angles to the interval [-pi, pi].
% 用于欧拉角残差，避免跨越 +/-pi 时出现不真实的大跳变。

a = mod(a + pi, 2*pi) - pi;
end
