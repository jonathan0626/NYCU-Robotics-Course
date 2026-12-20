function R = fromZYZ(z)
%FROMZYZ Form Rz(phi) * Ry(theta) * Rz(psi) from three angles in degrees.
validateattributes(z, {'numeric'}, {'real', 'finite', 'vector', 'numel', 3});
c = cosd(double(z));
s = sind(double(z));
R = [c(1), -s(1), 0; s(1), c(1), 0; 0, 0, 1] * ...
    [c(2), 0, s(2); 0, 1, 0; -s(2), 0, c(2)] * ...
    [c(3), -s(3), 0; s(3), c(3), 0; 0, 0, 1];
end
