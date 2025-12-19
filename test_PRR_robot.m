clc; clear;

% --- PRR Robot Parametreleri ---
% L3 = 20 cm = 0.2 m
L3 = 0.2;

% DH Parametreleri (Değişkenler için 0 yazıyoruz, sonra q_values ile dolacak)
% Sütunlar: [theta, d, a, alpha]
DH_Table = [
    0, 0, 0,  pi/2;  % Eklem 1 (Prizmatik, d1 değişken)
    0, 0, 0, -pi/2;  % Eklem 2 (Döner, th2 değişken)
    0, 0, L3, 0      % Eklem 3 (Döner, th3 değişken)
];

% Eklem Tipleri: 0=Revolute, 1=Prismatic
Joint_Types = [1; 0; 0]; % P - R - R

% --- Test Senaryosu ---
% d1 = 0, theta2 = 90 derece, theta3 = 0 derece
d1_val = 0;
th2_val = deg2rad(90);
th3_val = deg2rad(0);

q_input = [d1_val; th2_val; th3_val];

% --- Fonksiyonu Çağır ---
[T, J, P, R] = compute_jacobian_dh(DH_Table, Joint_Types, q_input);

% --- Sonuçları Yazdır ---
fprintf('--- SONUÇLAR ---\n');
fprintf('Uç İşlevci Pozisyonu (x,y,z):\n');
disp(P);

fprintf('Jacobian Matrisi (6x3):\n');
disp(J);

% Basit bir kontrol:
% Theta2 = 90 derece olduğunda robot kolu Y eksenine paralel hale gelir mi?
% Prizmatik eklem (d1) Z yönünde hız yaratıyor mu? (J'nin ilk sütununa bak)