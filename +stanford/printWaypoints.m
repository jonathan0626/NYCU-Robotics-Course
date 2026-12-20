function printWaypoints(route)
%PRINTWAYPOINTS Show the exact joint-space knots used for interpolation.
knots = array2table([route.branches, route.q], 'VariableNames', ...
    {'branch','q1_deg','q2_deg','d3_cm','q4_deg','q5_deg','q6_deg'}, ...
    'RowNames',{'A','B','C'});
disp(knots);
end
