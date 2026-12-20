function z = zyz(R)
%ZYZ Canonical [phi theta psi] in degrees, with theta in [0, 180].
validateattributes(R, {'numeric'}, {'real', 'finite', 'size', [3, 3]});
R = double(R);
if norm(R.' * R - eye(3), 'fro') > 1e-8 || abs(det(R) - 1) > 1e-8
    error('stanford:Rotation', 'Expected an orthonormal rotation with determinant +1.');
end

sinTheta = hypot(R(1,3), R(2,3));
theta = atan2d(sinTheta, R(3,3));
if sinTheta <= 1e-12
    % At either pole, choose one representative of the coupled Z rotations.
    phi = 0;
    theta = 180 * (R(3,3) < 0);
else
    phi = atan2d(R(2,3), R(1,3));
end
% Removing phi leaves Ry(theta)*Rz(psi). Its second row remains well
% conditioned at both poles and avoids division by sin(theta).
row = -sind(phi) * R(1,:) + cosd(phi) * R(2,:);
z = [phi, theta, atan2d(row(1), row(2))];
end
