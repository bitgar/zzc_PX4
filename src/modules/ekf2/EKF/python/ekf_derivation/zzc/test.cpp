// Equations for covariance matrix prediction, without process noise!
const float PS0 = P(0,1) + P(1,1)*dt;


nextP(0,0) = P(0,0) + P(0,1)*dt + PS0*dt;
nextP(0,1) = PS0*k1;
nextP(1,1) = P(1,1)*powf(k1, 2);


