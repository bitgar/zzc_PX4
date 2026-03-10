// Equations for covariance matrix prediction, without process noise!
const float PS0 = 0.5F*powf(dt, 2);
const float PS1 = P(0,1) + P(1,1)*dt + P(1,2)*PS0;
const float PS2 = P(1,2)*dt;
const float PS3 = P(0,2) + P(2,2)*PS0 + PS2;
const float PS4 = P(1,2) + P(2,2)*dt;


nextP(0,0) = P(0,0) + P(0,1)*dt + P(0,2)*PS0 + PS0*PS3 + PS1*dt;
nextP(0,1) = PS1 + PS3*dt;
nextP(1,1) = P(1,1) + PS2 + PS4*dt;
nextP(0,2) = PS3*k1;
nextP(1,2) = PS4*k1;
nextP(2,2) = P(2,2)*powf(k1, 2);
nextP(0,3) = p1*(P(0,3) + P(1,3)*dt + P(2,3)*PS0);
nextP(1,3) = p1*(P(1,3) + P(2,3)*dt);
nextP(2,3) = P(2,3)*k1*p1;
nextP(3,3) = P(3,3)*powf(p1, 2);


// Writing original P matrix to file!


P(0,0) = P(0,0);
P(0,1) = P(0,1);
P(1,1) = P(1,1);
P(0,2) = P(0,2);
P(1,2) = P(1,2);
P(2,2) = P(2,2);
P(0,3) = P(0,3);
P(1,3) = P(1,3);
P(2,3) = P(2,3);
P(3,3) = P(3,3);


// Writing A matrix to file!


A(0,0) = 1;
A(0,1) = dt;
A(1,1) = 1;
A(0,2) = 0.5F*powf(dt, 2);
A(1,2) = dt;
A(2,2) = k1;
A(0,3) = 0;
A(1,3) = 0;
A(2,3) = 0;
A(3,3) = p1;


// Writing G matrix to file!


G(0,0) = 0;
G(0,1) = 0;
G(1,1) = 0;
G(0,2) = 0;
G(1,2) = 0;
G(2,2) = 0;
G(0,3) = 0;
G(1,3) = 0;
G(2,3) = 0;
G(3,3) = 0;


