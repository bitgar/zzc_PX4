// Equations for covariance matrix prediction, without process noise!
const float PS0 = P(0,1) + P(1,1)*dt;


nextP(0,0) = P(0,0) + P(0,1)*dt + PS0*dt;
nextP(0,1) = PS0*k1;
nextP(1,1) = P(1,1)*powf(k1, 2);


// Writing original P matrix to file!


P(0,0) = P(0,0);
P(0,1) = P(0,1);
P(1,1) = P(1,1);


// Writing A matrix to file!


A(0,0) = 1;
A(0,1) = dt;
A(1,1) = k1;


// Writing G matrix to file!


G(0,0) = 0;
G(0,1) = 0;
G(1,1) = 0;


