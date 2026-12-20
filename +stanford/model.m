function m = model(unit)
%MODEL Stanford arm geometry and inclusive joint bounds in degrees and cm or in.
if nargin == 0
    unit = 'cm';
end
if isstring(unit) && isscalar(unit)
    unit = char(unit);
end
switch unit
    case 'cm'
        scale = 2.54;
    case 'in'
        scale = 1;
    otherwise
        error('stanford:Unit', 'Choose ''cm'' or ''in'' for linear distances.');
end

m.unit = unit;
m.d2 = 6.375 * scale;
maximum = [160; 125; 30 * scale; 140; 100; 260];
m.limits = [-maximum, maximum];
end
