clear all; close all

%% konfiguracja
info = 0; % 1 - czy wyswietlac info o osobliwosciach
var = 3; % 1 - funckja wymierna, 2 - tw. Hadamana, 3 - własnoci szczególne, 4 - DLS, 5 - transpozycja
%% algorytm 
% horyzont sterowania
Tmax = 1;
t_span = linspace(0,Tmax,10);

% deinicja układu sterowania i funkcji wyjcia
G = @(q) [cos(q(3)), 0; sin(q(3)), 0; 0, 1];
dqdt = @(t, q, u) G(q) * u;
k_fun = @(q) q;

% parametryzacja sterowania, baza Taylora
T = Tmax;
lambda = [0.1, 0.1, 0.1, 0.1]';
P = @(t) [cos(1*pi*t/T), sin(1*pi*t/T), 0,             0;
            0,           0,             cos(2*pi*t/T), sin(2*pi*t/T)];

% układ zlinearyzowany
A = @(t, q, u) [0, 0, -sin(q(3))*u(1); 0, 0, cos(q(3))*u(1); 0, 0, 0];
B = @(t, q) [ cos(q(3)), 0; sin(q(3)), 0; 0, 1];
C = eye(3);
D = [];

% pocztkowe położenie i żadana konfunguracja
q_0 = [0.5,1,pi/4]';
y_T = [4,6,pi/2]';
Phi_0 = eye(3);
S0 = [q_0; Phi_0(:)]; % Wektor 12x1
gamma = 0.2; % wpsólczynnik poprawki


N_iter = 100;
for k = 1:N_iter
    lambda_k = lambda;
    
    ode_sys = @(t, S) variated_system(t, S, P, lambda_k, G, A);
    [t_grid, S_sol] = ode45(ode_sys, t_span, S0);
    
    Phi_T_0 = reshape(S_sol(end, 4:12), 3, 3);
    q_T = S_sol(end, 1:3)';

    % Wyznaczenie całej macierzy przejcia
    N = length(t_grid); 
    Phi_T_t = zeros(3, 3, N); 
    for i = 1:N 
        Phi_t_0 = reshape(S_sol(i, 4:12), 3, 3); 
        Phi_T_t(:, :, i) = Phi_T_0 / Phi_t_0; 
    end

    N = length(t_grid); 
    m = length(lambda); % Liczba parametrów lambda (np. 4) 
    r = size(C, 1);     % Wymiar przestrzeni zadań (np. 3)

    % Obliczenie jakobianu
    J_t = zeros(r, m, N);

    for i = 1:N 
        t_i = t_grid(i); 
        q_i = S_sol(i, 1:3)';
        % J\_lambda(t) =  Phi(T, t\_i) \* B(t\_i, q\_i) \* P(t\_i) 
        J_t(:, :, i) =  Phi_T_t(:, :, i) * B(t_i, q_i) * P(t_i); 
    end
    
    J_lambda = C *trapz(t_grid, J_t, 3);

    e_k = k_fun(q_T) - y_T;
    
    J = J_lambda;
    D_mat = J*J';
    I = eye(3);
    
    if info == 1
        singularity_info(D_mat, k, lambda_k, q_T)
    end

    delta_xi = calculate_delta_xi(D_mat, gamma, I, e_k, var, J);
    lambda = lambda + delta_xi;
end


% podaje dwa równania rózniczkowe na raz: równanie ruchu i wariacyjne 
% aby wyznaczyć zmianę sterowań i macierz trazycji (dla układu zlinearyzowanego)
function dS = variated_system(t, S, P, lambda, G, A) 
    q = S(1:3); 
    
    % równanie ruchu
    u = P(t) * lambda; 
    dq = G(q) * u; 

    % eównanie wariacyjne: d/dt Phi(t,0) = A(t) * Phi(t,0);
    Phi = reshape(S(4:12), 3, 3); 
    A_t = A(t, q, u); 
    dPhi = A_t * Phi; 
    
    dS = [dq; dPhi(:)]; 
end


%% wizuaizacja
plot_trajectory(t_grid, C, S_sol, Tmax, y_T, k_fun)