// Equations for covariance matrix prediction, without process noise!
const float PS0 = P(0,1) + P(1,1)*dt;
const float PS1 = P(1,3)*dt;
const float PS2 = P(0,3) + PS1;
const float PS3 = P(0,2) + P(1,2)*dt;
const float PS4 = PS2*k1;
const float PS5 = p1*(P(0,4) + P(1,4)*dt);
const float PS6 = P(1,1) + PS1;
const float PS7 = P(1,3) + P(3,3)*dt;
const float PS8 = P(1,2) + P(2,3)*dt;
const float PS9 = PS7*k1;
const float PS10 = p1*(P(1,4) + P(3,4)*dt);
const float PS11 = P(2,3)*k1;
const float PS12 = P(2,4)*p1;
const float PS13 = P(3,4)*k1*p1;


nextP(0,0) = P(0,0) + P(0,1)*dt + PS0*dt + epi_h_var;
nextP(0,1) = PS0 + PS2*dt;
nextP(1,1) = PS6 + PS7*dt + epi_v_var;
nextP(0,2) = PS3;
nextP(1,2) = PS8;
nextP(2,2) = P(2,2) + epi_ev_var;
nextP(0,3) = PS4;
nextP(1,3) = PS9;
nextP(2,3) = PS11;
nextP(3,3) = P(3,3)*powf(k1, 2) + epi_a_var;
nextP(0,4) = PS5;
nextP(1,4) = PS10;
nextP(2,4) = PS12;
nextP(3,4) = PS13;
nextP(4,4) = P(4,4)*powf(p1, 2) + powf(dt, 2)*epi_ea_var;


// 上一时刻的协方差矩阵P_k1为
P_k1(0,0) = P(0,0);
P_k1(1,0) = P(0,1);
P_k1(2,0) = P(0,2);
P_k1(3,0) = P(0,3);
P_k1(4,0) = P(0,4);
P_k1(0,1) = P(0,1);
P_k1(1,1) = P(1,1);
P_k1(2,1) = P(1,2);
P_k1(3,1) = P(1,3);
P_k1(4,1) = P(1,4);
P_k1(0,2) = P(0,2);
P_k1(1,2) = P(1,2);
P_k1(2,2) = P(2,2);
P_k1(3,2) = P(2,3);
P_k1(4,2) = P(2,4);
P_k1(0,3) = P(0,3);
P_k1(1,3) = P(1,3);
P_k1(2,3) = P(2,3);
P_k1(3,3) = P(3,3);
P_k1(4,3) = P(3,4);
P_k1(0,4) = P(0,4);
P_k1(1,4) = P(1,4);
P_k1(2,4) = P(2,4);
P_k1(3,4) = P(3,4);
P_k1(4,4) = P(4,4);


// 状态转移矩阵A为
A(0,0) = 1;
A(1,0) = 0;
A(2,0) = 0;
A(3,0) = 0;
A(4,0) = 0;
A(0,1) = dt;
A(1,1) = 1;
A(2,1) = 0;
A(3,1) = 0;
A(4,1) = 0;
A(0,2) = 0;
A(1,2) = 0;
A(2,2) = 1;
A(3,2) = 0;
A(4,2) = 0;
A(0,3) = 0;
A(1,3) = dt;
A(2,3) = 0;
A(3,3) = k1;
A(4,3) = 0;
A(0,4) = 0;
A(1,4) = 0;
A(2,4) = 0;
A(3,4) = 0;
A(4,4) = p1;


// 控制影响矩阵G为
G(0,0) = 1;
G(1,0) = 0;
G(2,0) = 0;
G(3,0) = 0;
G(4,0) = 0;
G(0,1) = 0;
G(1,1) = 1;
G(2,1) = 0;
G(3,1) = 0;
G(4,1) = 0;
G(0,2) = 0;
G(1,2) = 0;
G(2,2) = 1;
G(3,2) = 0;
G(4,2) = 0;
G(0,3) = 0;
G(1,3) = 0;
G(2,3) = 0;
G(3,3) = 1;
G(4,3) = 0;
G(0,4) = 0;
G(1,4) = 0;
G(2,4) = 0;
G(3,4) = 0;
G(4,4) = dt;


// 量测矩阵H为
H(0,0) = 0;
H(1,0) = 0;
H(2,0) = 0;
H(0,1) = 0;
H(1,1) = 1;
H(2,1) = 0;
H(0,2) = 0;
H(1,2) = 1;
H(2,2) = 1;
H(0,3) = 1;
H(1,3) = 0;
H(2,3) = 0;
H(0,4) = 0;
H(1,4) = 0;
H(2,4) = 0;


// 量测噪声矩阵R为
R(0,0) = acctrueVar;
R(1,0) = 0;
R(2,0) = 0;
R(0,1) = 0;
R(1,1) = velmesVar;
R(2,1) = 0;
R(0,2) = 0;
R(1,2) = 0;
R(2,2) = veldriftVar;


// 矩阵S为
S(0,0) = b;
S(1,0) = 0;
S(0,1) = 0;
S(1,1) = 5;


// Intermediate variables


// 矩阵S的行列式值为
S_det_inv = (1.0F/5.0F)/b;


