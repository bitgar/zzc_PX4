#!/usr/bin/env python3

from sympy import *
from code_gen import *

# q: quaternion describing rotation from frame 1 to frame 2
# returns a rotation matrix derived form q which describes the same
# rotation

def create_cov_matrix(i, j):
    if j >= i:
        return Symbol("P(" + str(i) + "," + str(j) + ")", real=True)
        # legacy array format
        # return Symbol("P[" + str(i) + "][" + str(j) + "]", real=True)
    else:
        return 0

def create_Tbs_matrix(i, j):
    return Symbol("Tbs(" + str(i) + "," + str(j) + ")", real=True)
    # legacy array format
    # return Symbol("Tbs[" + str(i) + "][" + str(j) + "]", real=True)

def create_symmetric_cov_matrix():
    # define a symbolic covariance matrix
    P = Matrix(5,5,create_cov_matrix)

    for index in range(5):
        for j in range(5):
            if index > j:
                P[index,j] = P[j,index]

    return P

# generate equations for observation vector innovation variances
def generate_observation_vector_innovation_variances(P,state,observation,variance,n_obs):
    H = observation.jacobian(state)
    innovation_variance = zeros(n_obs,1)
    for index in range(n_obs):
        H[index,:] = Matrix([observation[index]]).jacobian(state)
        innovation_variance[index] = H[index,:] * P * H[index,:].T + Matrix([variance])

    IV_simple = cse(innovation_variance, symbols("IV0:1000"), optimizations='basic')

    return IV_simple

# generate equations for observation Jacobian and Kalman gain
def generate_observation_equations(P,state,observation,variance,varname="HK"):
    H = Matrix([observation]).jacobian(state)
    innov_var = H * P * H.T + Matrix([variance])
    assert(innov_var.shape[0] == 1)
    assert(innov_var.shape[1] == 1)
    K = P * H.T / innov_var[0,0]
    extension="0:1000"
    var_string = varname+extension
    HK_simple = cse(Matrix([H.transpose(), K]), symbols(var_string), optimizations='basic')

    return HK_simple

# generate equations for observation vector Jacobian and Kalman gain
# n_obs is the vector dimension and must be >= 2
def generate_observation_vector_equations(P,state,observation,variance,n_obs):
    K = zeros(5,n_obs)
    H = observation.jacobian(state)
    HK = zeros(n_obs*60,1)
    for index in range(n_obs):
        H[index,:] = Matrix([observation[index]]).jacobian(state)
        innov_var = H[index,:] * P * H[index,:].T + Matrix([variance])
        assert(innov_var.shape[0] == 1)
        assert(innov_var.shape[1] == 1)
        K[:,index] = P * H[index,:].T / innov_var[0,0]
        HK[index*8:(index+1)*8,0] = Matrix([H[index,:].transpose(), K[:,index]])

    HK_simple = cse(HK, symbols("HK0:1000"), optimizations='basic')

    return HK_simple

# write single observation equations to file
def write_equations_to_file(equations,code_generator_id,n_obs):
    if (n_obs < 1):
        return

    if (n_obs == 1):
        code_generator_id.print_string("Sub Expressions")
        code_generator_id.write_subexpressions(equations[0])
        code_generator_id.print_string("Observation Jacobians")
        code_generator_id.write_matrix(Matrix(equations[1][0][0:5]), "Hfusion", False, ".at<", ">()")
        code_generator_id.print_string("Kalman gains")
        code_generator_id.write_matrix(Matrix(equations[1][0][5:]), "Kfusion", False, "(", ")")
    else:
        code_generator_id.print_string("Sub Expressions")
        code_generator_id.write_subexpressions(equations[0])
        for axis_index in range(n_obs):
            start_index = axis_index*8
            code_generator_id.print_string("Observation Jacobians - axis %i" % axis_index)
            code_generator_id.write_matrix(Matrix(equations[1][0][start_index:start_index+4]), "Hfusion", False, ".at<", ">()")
            code_generator_id.print_string("Kalman gains - axis %i" % axis_index)
            code_generator_id.write_matrix(Matrix(equations[1][0][start_index+4:start_index+8]), "Kfusion", False, "(", ")")

    return

# Derive equations for sequential fusion of body frame velocity measurements
def body_frame_velocity_observation(P,state,R_to_body,vx,vy,vz):
    obs_var = symbols("R_VEL", real=True) # measurement noise variance

    # Calculate earth relative velocity in a non-rotating sensor frame
    vel_bf = R_to_body * Matrix([vx,vy,vz])

    vel_bf_code_generator = CodeGenerator("./generated/vel_bf_generated.cpp")
    axes = [0,1,2]
    H_obs = vel_bf.jacobian(state) # observation Jacobians
    K_gain = zeros(5,3)
    for index in axes:
        equations = generate_observation_equations(P,state,vel_bf[index],obs_var)

        vel_bf_code_generator.print_string("axis %i" % index)
        vel_bf_code_generator.write_subexpressions(equations[0])
        vel_bf_code_generator.write_matrix(Matrix(equations[1][0][0:5]), "H_VEL", False, "(", ")")
        vel_bf_code_generator.write_matrix(Matrix(equations[1][0][5:]), "Kfusion", False, "(", ")")

    vel_bf_code_generator.close()

    # calculate a combined result for a possible reduction in operations, but will use more stack
    equations = generate_observation_vector_equations(P,state,vel_bf,obs_var,3)

    vel_bf_code_generator_alt = CodeGenerator("./generated/vel_bf_generated_alt.cpp")
    write_equations_to_file(equations,vel_bf_code_generator_alt,3)
    vel_bf_code_generator_alt.close()

# derive equations for fusion of lateral body acceleration (multirotors only)
def body_frame_accel_observation(P,state,R_to_body,vx,vy,vz,wx,wy):
    obs_var = symbols("R_ACC", real=True) # measurement noise variance
    Kaccx = symbols("Kaccx", real=True) # measurement noise variance
    Kaccy = symbols("Kaccy", real=True) # measurement noise variance

    # use relationship between airspeed along the X and Y body axis and the
    # drag to predict the lateral acceleration for a multirotor vehicle type
    # where propulsion forces are generated primarily along the Z body axis

    vrel = R_to_body*Matrix([vx-wx,vy-wy,vz]) # predicted wind relative velocity

    # Use this nonlinear model for the prediction in the implementation only
    # It uses a ballistic coefficient for each axis and a propeller momentum drag coefficient
    #
    # accXpred = -sign(vrel[0]) * vrel[0]*(0.5*rho*vrel[0]/BCoefX + MCoef) # predicted acceleration measured along X body axis
    # accYpred = -sign(vrel[1]) * vrel[1]*(0.5*rho*vrel[1]/BCoefY + MCoef) # predicted acceleration measured along Y body axis
    #
    # BcoefX and BcoefY have units of Kg/m^2
    # Mcoef has units of 1/s

    # Use a simple viscous drag model for the linear estimator equations
    # Use the the derivative from speed to acceleration averaged across the
    # speed range. This avoids the generation of a dirac function in the derivation
    # The nonlinear equation will be used to calculate the predicted measurement in implementation
    observation = Matrix([-Kaccx*vrel[0],-Kaccy*vrel[1]])

    acc_bf_code_generator  = CodeGenerator("./generated/acc_bf_generated.cpp")
    H = observation.jacobian(state)
    K = zeros(5,2)
    axes = [0,1]
    for index in axes:
        equations = generate_observation_equations(P,state,observation[index],obs_var)
        acc_bf_code_generator.print_string("Axis %i equations" % index)
        write_equations_to_file(equations,acc_bf_code_generator,1)

    acc_bf_code_generator.close()

    # calculate a combined result for a possible reduction in operations, but will use more stack
    equations = generate_observation_vector_equations(P,state,observation,obs_var,2)

    acc_bf_code_generator_alt  = CodeGenerator("./generated/acc_bf_generated_alt.cpp")
    write_equations_to_file(equations,acc_bf_code_generator_alt,3)
    acc_bf_code_generator_alt.close()

    return


def generate_code():
    print('Starting code generation:')
    print('Creating symbolic variables ...')

    dt = symbols("dt", real=True)  # dt

    # 系统白噪声
    epi_h,epi_v,epi_ev,epi_a,epi_ea = symbols("epi_h epi_v epi_ev epi_a epi_ea", real=True);
    epi_noise = Matrix([epi_h,epi_v,epi_ev,epi_a,epi_ea])

    u = Matrix([epi_noise])
    # 上面这个矩阵是5x1

    # 控制输入对应的5个噪声
    # input noise
    epi_h_var, epi_v_var, epi_ev_var, epi_a_var,epi_ea_var = symbols("epi_h_var epi_v_var epi_ev_var epi_a_var epi_ea_var", real=True)

    var_u = Matrix.diag(epi_h_var, epi_v_var, epi_ev_var, epi_a_var,epi_ea_var)

    # define state vector
    k1_now = symbols("k1", real=True)
    k1 = Matrix([k1_now])

    p1_now = symbols("p1", real=True)
    p1 = Matrix([p1_now])

    error_accel = symbols("e_az", real=True)
    ea = Matrix([error_accel])

    accel = symbols("az", real=True)
    a = Matrix([accel])

    # velocity in NED local frame (north, east, down)
    vz = symbols("vd", real=True)
    v = Matrix([vz])

    error_vel = symbols("e_vz", real=True)
    ev = Matrix([error_vel])

    # position in NED local frame (north, east, down)
    pz = symbols("pd", real=True)
    p = Matrix([pz])

    # state vector at arbitrary time t
    state = Matrix([p,v,ev,a,ea])

    print('Defining state propagation ...')
    p_new = p + v * dt;
    v_new = v + a * dt
    ev_new = ev;
    a_new = k1*a;
    ea_new = p1*ea;

    # predicted state vector at time t + dt
    state_new = Matrix([p_new, v_new,ev_new, a_new, ea_new])

    print('Computing state propagation jacobian ...')
    A = state_new.jacobian(state)

    G = state_new.jacobian(u)
    G[0,0] = 1
    G[1,1] = 1
    G[2,2] = 1
    G[3,3] = 1
    G[4,4] = dt

    P_k1 = create_symmetric_cov_matrix()

    print('Computing covariance propagation ...')
    P_k_k1 = A * P_k1 * A.T + G * var_u * G.T

    # for index in range(5):
    #     for j in range(5):
    #         if index > j:
    #             P_new[index,j] = 0

    print('Simplifying covariance propagation ...')
    P_new_simple = cse(P_k_k1, symbols("PS0:400"), optimizations='basic')

    acctrueVar = symbols("acctrueVar", real=True)
    velmesVar = symbols("velmesVar", real=True)
    veldriftVar = symbols("veldriftVar", real=True)
    H = Matrix([[0,0,0,1,0],[0,1,1,0,0],[0,0,1,0,0]])


    R = Matrix([[acctrueVar , 0,0],[0 , velmesVar,0],[0,0,veldriftVar]])

    # S = H * P_k_k1 * H.T + R
    S = Matrix(2,2,lambda i, j: 0)
    # S[0,0] = 2
    S[0,0] = Symbol("b", real=True)
    S[0,1] = 0
    S[1,0] = 0
    S[1,1] = 5

    S_det_inv = 1 / S.det()
    t, [S_det_inv_s] = cse([S_det_inv], symbols("t0:1000"), optimizations='basic')

    # S_inv = S.inv()
    # K = (P_k_k1 * H.T) * S_inv
    # P_k = P_k_k1 - K * S * K.T
    # t, [S_det_inv_s, S_inv_s, K_s, P_new_s] = cse([S_det_inv, S_inv, K, P_new], symbols("t0:1000"), optimizations='basic')

    print('Writing covariance propagation to file ...')
    cov_code_generator = CodeGenerator("./zzc/state_5_v1.cpp")
    cov_code_generator.print_string("Equations for covariance matrix prediction, without process noise!")
    cov_code_generator.write_subexpressions(P_new_simple[0])
    cov_code_generator.write_matrix(Matrix(P_new_simple[1]), "nextP", True, "(", ")")

    cov_code_generator.print_string("上一时刻的协方差矩阵P_k1为")
    cov_code_generator.write_matrix(Matrix(P_k1), "P_k1", False)

    cov_code_generator.print_string("状态转移矩阵A为")
    cov_code_generator.write_matrix(Matrix(A), "A", False)
    cov_code_generator.print_string("控制影响矩阵G为")
    cov_code_generator.write_matrix(Matrix(G), "G", False)
    cov_code_generator.print_string("量测矩阵H为")
    cov_code_generator.write_matrix(Matrix(H), "H", False)
    cov_code_generator.print_string("量测噪声矩阵R为")
    cov_code_generator.write_matrix(Matrix(R), "R", False)
    cov_code_generator.print_string("矩阵S为")
    cov_code_generator.write_matrix(Matrix(S), "S", False)
    cov_code_generator.print_string("Intermediate variables")
    cov_code_generator.write_subexpressions(t)
    cov_code_generator.print_string("矩阵S的行列式值为")
    # print(S_det_inv)
    # cov_code_generator.write_matrix(Matrix(S_det_inv_s), "S_det_inv", True)
    # cov_code_generator.write_matrix(Matrix([[S_det_inv_s]]), "_ekf_gsf[model_index].S_det_inverse", False)
    cov_code_generator.write_matrix(Matrix([[S_det_inv_s]]), "S_det_inv", False)
    # cov_code_generator.print_string("矩阵S的逆矩阵S_inv为")
    # cov_code_generator.write_matrix(Matrix(S_inv), "S_inv", False)
    # cov_code_generator.print_string("kalman增益矩阵K为")
    # cov_code_generator.write_matrix(Matrix(K), "K", False)
    # cov_code_generator.print_string("当前时刻的协方差矩阵P_k为")
    # cov_code_generator.write_matrix(Matrix(P_k), "P_k", False)





    cov_code_generator.close()

    print('Finished')


if __name__ == "__main__":
    generate_code()
