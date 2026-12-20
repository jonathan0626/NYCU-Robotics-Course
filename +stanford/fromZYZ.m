function R = fromZYZ(z)
%FROMZYZ Rz(phi)*Ry(theta)*Rz(psi) in degrees. N rows give 3-by-3-by-N.
validateattributes(z, {'numeric'}, {'real','finite','nonempty','2d'});
if isvector(z) && numel(z) == 3
    z = reshape(z,1,3);
end
if size(z,2) ~= 3
    error('stanford:Angles','Provide one [phi theta psi] row per rotation.');
end
c = cosd(double(z));
s = sind(double(z));
% Expand the product by columns, stacking each rotation as one page.
v = [c(:,1).*c(:,2).*c(:,3)-s(:,1).*s(:,3), ...
     s(:,1).*c(:,2).*c(:,3)+c(:,1).*s(:,3), ...
    -s(:,2).*c(:,3), ...
    -c(:,1).*c(:,2).*s(:,3)-s(:,1).*c(:,3), ...
    -s(:,1).*c(:,2).*s(:,3)+c(:,1).*c(:,3), ...
     s(:,2).*s(:,3), c(:,1).*s(:,2), s(:,1).*s(:,2), c(:,2)];
R = reshape(v.',3,3,[]);
end
