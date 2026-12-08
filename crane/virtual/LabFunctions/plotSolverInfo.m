function [ ] = plotSolverInfo( t, sta, ct )
%PLOTSOLVERINFO Plot the status and computation time for the solver

figure('Name', 'Computation Performance');

% Plot the computation time
subplot(2, 1, 1);
plot(t, ct);
title('Controller Computation Time');
ylabel('seconds');

% Plot the solver status
subplot(2, 1, 2);
plot(t, sta);
title('Solver Iterations');
xlabel('Time (s)');

end

