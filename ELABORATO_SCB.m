% ELABORATO SCB

clc; close all; clear

%% DEFINIZIONE MATRICI DINAMICHE DEL SISTEMA

A = [0 1; -10.96 -5.81];
B = [0; 10.96];
C = [1 0];
D = 0;

%% ANALISI DI CONTROLLABILITA' ED OSSERVABILITA'  

Wc = ctrb(A,B);
rc = rank(Wc);

Wo = obsv(A,C);
ro = rank(Wo);

%% RISPOSTA AL GRADINO

sys = ss(A,B,C,D);
f = figure;
step(sys);
saveas(f, 'gradino.png');


%% CONTROLLO NELLO SPAZIO DI STATO

K = place(A,B, [-15,-150]);
Kr = inv(-C*inv(A-B*K)*B);

out1 = sim('Simulink_Elaborato_ControlloSS.slx');

t = out1.tout;
r = out1.r;
u = out1.u;
x = out1.x;
y = out1.y;

f1 = figure;
plot(t, x, 'LineWidth', 2);
xlabel('time [s]');
ylabel('N, N/s');
title('Stati');
legend('x1(t)', 'x2(t)');
grid on;
saveas(f1, 'Stati.png');

f2 = figure;
plot(t, u, 'LineWidth', 2);
xlabel('time [s]');
ylabel('N/s^2');
title('Ingresso di controllo');
grid on;
saveas(f2, 'Ingresso_di_controllo.png');

f3 = figure;
plot(t, r, t, y, 'LineWidth', 2);
xlabel('time [s]');
ylabel('N');
title('Uscita');
legend('r(t)', 'y(t)');
grid on;
saveas(f3, 'Uscita.png');

%% CONTROLLORE NEL DOMINIO DI LAPLACE

s = tf('s');
G = 10.96/(s^2 + 5.81*s + 10.96);
f4 = figure;
rlocus(G);
title('LDR');
saveas(f4, 'LDR.png');

Cont = (s+15)/(s+150); % Controllore

out2 = sim('Simulink_Elaborato_Controllo_L.slx');

t2 = out2.tout;
u2 = out2.ingresso_s;
y2 = out2.uscita_s;

%% CONTROLLORE IN FREQUENZA

f5 = figure;
margin(G);
saveas(f5, 'Bode.png');

% Controllore
k = 290;
Contf = (k/s)*((s+3)^2/(s+200));
L = Contf*G;

f6 = figure;
margin(L);
hold on;
xline(0.5, '--r', 'omega = 0.5 rad/s', 'LabelOrientation', 'horizontal', 'LabelVerticalAlignment', 'top');
xline(100, '--b', 'omega = 100 rad/s', 'LabelOrientation', 'horizontal', 'LabelVerticalAlignment', 'top');
saveas(f6, "Bode_L.png");
