function z = zyz(R)
%ZYZ Canonical [phi theta psi] in degrees for one or more rotation pages.
validateattributes(R, {'numeric'}, {'real','finite','nonempty'});
if size(R,1) ~= 3 || size(R,2) ~= 3 || ndims(R) > 3
    error('stanford:Rotation','Expected a 3-by-3 rotation or stack of rotations.');
end
R = double(R);
orthogonal = pagemtimes(R,'transpose',R,'none') - eye(3);
determinants = sum(cross(R(:,1,:),R(:,2,:),1) .* R(:,3,:),1);
if any(sum(orthogonal.^2,[1 2]) > 1e-16,'all') || any(abs(determinants-1) > 1e-8,'all')
    error('stanford:Rotation','Expected orthonormal rotations with determinant +1.');
end

R = permute(R,[3 1 2]);
sinTheta = hypot(R(:,1,3), R(:,2,3));
theta = atan2d(sinTheta, R(:,3,3));
phi = atan2d(R(:,2,3), R(:,1,3));
% At a pole, choose a representative of the coupled Z rotations.
pole = sinTheta <= 1e-12;
phi(pole) = 0;
theta(pole) = 180 * (R(pole,3,3) < 0);
% After removing phi, the second row gives psi without dividing by sin(theta).
s = sind(phi);
c = cosd(phi);
psi = atan2d(c.*R(:,2,1) - s.*R(:,1,1), c.*R(:,2,2) - s.*R(:,1,2));
z = [phi, theta, psi];
end
