function  plot_trajectory(t_grid, C, S_sol, T, y_T, k_fun)
% 1. Wyznaczenie y(t) dla każdego kroku czasowego t_grid 
N = length(t_grid); 
r = size(C, 1); 
y_traj = zeros(r, N);

for i = 1:N 
    q_i = S_sol(i, 1:3)'; 
    y_traj(:, i) = k_fun(q_i); 
end

% 2. Rysowanie wykresu y(t) figure; 
plot(t_grid, y_traj(1, :), 'LineWidth', 1.8); 
hold on; plot(t_grid, y_traj(2, :), 'LineWidth', 1.8); 
plot(t_grid, y_traj(3, :), 'LineWidth', 1.8); 
% Zaznaczenie wartości docelowych y_d w chwili T 
plot(T, y_T(1), 'o', 'MarkerSize', 7, 'LineWidth', 1.5); 
plot(T, y_T(2), 'o', 'MarkerSize', 7, 'LineWidth', 1.5); 
plot(T, y_T(3), 'o', 'MarkerSize', 7, 'LineWidth', 1.5); 
grid on; xlabel('Czas t [s]'); ylabel('Współrzędne wyjścia y(t)'); 
title('Przebieg składowych wektora y(t) w czasie'); 
legend('y\_1(t) [x]', 'y\_2(t) [y]', 'y\_3(t) [\theta]', ...
    'y\_{T,1}', 'y\_{T,2}', 'y\_{T,3}', 'Location', 'best');

end

