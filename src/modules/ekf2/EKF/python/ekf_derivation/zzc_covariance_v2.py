#!/usr/bin/env python3

from sympy import *
from code_gen import *

# q: quaternion describing rotation from frame 1 to frame 2
# returns a rotation matrix derived form q which describes the same
# rotation

def create_cov_matrix(i, j):
    # if j >= i:
    #     return Symbol("P(" + str(i) + "," + str(j) + ")", real=True)
    #     # legacy array format
    #     # return Symbol("P[" + str(i) + "][" + str(j) + "]", real=True)
    # else:
    #     return 0

    # return Symbol("P(" + str(i) + "," + str(i) + ")", real=True)
    return Symbol("P(" + str(1) + "," + str(1) + ")", real=True)
    # if j >= i:
    #     return Symbol("P(" + str(1) + "," + str(1) + ")", real=True)
    #     # legacy array format
    #     # return Symbol("P[" + str(i) + "][" + str(j) + "]", real=True)
    # else:
    #     return 0

def create_Tbs_matrix(i, j):
    return Symbol("Tbs(" + str(i) + "," + str(j) + ")", real=True)
    # legacy array format
    # return Symbol("Tbs[" + str(i) + "][" + str(j) + "]", real=True)

def create_symmetric_cov_matrix():
    # define a symbolic covariance matrix
    P = Matrix(4,4,create_cov_matrix)

    for index in range(4):
        for j in range(4):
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
    K = zeros(4,n_obs)
    H = observation.jacobian(state)
    HK = zeros(n_obs*48,1)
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
# 下面这个函数我应该不用修改
def write_equations_to_file(equations,code_generator_id,n_obs):
    if (n_obs < 1):
        return

    if (n_obs == 1):
        code_generator_id.print_string("Sub Expressions")
        code_generator_id.write_subexpressions(equations[0])
        code_generator_id.print_string("Observation Jacobians")
        code_generator_id.write_matrix(Matrix(equations[1][0][0:4]), "Hfusion", False, ".at<", ">()")
        code_generator_id.print_string("Kalman gains")
        code_generator_id.write_matrix(Matrix(equations[1][0][4:]), "Kfusion", False, "(", ")")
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

def create_test_cov_matrix():
    # define a symbolic covariance matrix
    # 定义一个符号协方差矩阵
    # P = Matrix(4,4,lambda i, j: 0)

    # P[0,0] = Symbol("aaa", real=True);
    # P[0,1] = Symbol("b", real=True);
    # P[0,2] = Symbol("c", real=True);
    # P[0,3] = Symbol("d", real=True);

    # P[1,0] = Symbol("a1", real=True);
    # P[1,1] = Symbol("b1", real=True);
    # P[1,2] = Symbol("c1", real=True);
    # P[1,3] = Symbol("d1", real=True);

    # P[2,0] = Symbol("a2", real=True);
    # P[2,1] = Symbol("b2", real=True);
    # P[2,2] = Symbol("c2", real=True);
    # P[2,3] = Symbol("d2", real=True);

    # P[3,0] = Symbol("a3", real=True);
    # P[3,1] = Symbol("b3", real=True);
    # P[3,2] = Symbol("c3", real=True);
    # P[3,3] = Symbol("d3", real=True);

    # for index in range(4):
    #     for j in range(4):
    #         if index > j:
    #             P[index,j] = P[j,index]

    return P

def yaw_estimator():
    # propagate covariance matrix
    # 往前递推协方差矩阵。这个矩阵里都是P(i,j)这种符号元素
    # P = create_test_cov_matrix()
    # P_new_simple = cse(P, symbols("S0:1000"), optimizations='basic')

    P = Matrix(2,2,lambda i, j: 0)
    P[0,0] = Symbol("b", real=True);
    P[0,1] = Symbol("b", real=True);
    P[1,1] = Symbol("b", real=True);

    G = Matrix(2,2,lambda i, j: 0)
    G[0,0] = 1
    G[0,1] = 2
    G[1,0] = 3
    G[1,1] = 4

    PG = P*G
    P_inv = P.inv()

    yaw_estimator_covariance_generator = CodeGenerator("./zzc/test_write_string_etc.cpp")
    yaw_estimator_covariance_generator.print_string("矩阵P为")
    yaw_estimator_covariance_generator.write_matrix(Matrix(P), "P", False)
    yaw_estimator_covariance_generator.print_string("矩阵G为")
    yaw_estimator_covariance_generator.write_matrix(Matrix(G), "G", False)

    yaw_estimator_covariance_generator.print_string("矩阵P乘以G得到")
    yaw_estimator_covariance_generator.write_matrix(Matrix(PG), "result", False)

    yaw_estimator_covariance_generator.print_string("矩阵P的逆矩阵")
    yaw_estimator_covariance_generator.write_matrix(Matrix(P_inv), "P_inv", False)

    # yaw_estimator_covariance_generator.print_string("原矩阵元素化简")
    # yaw_estimator_covariance_generator.write_subexpressions(P_new_simple[0])
    # yaw_estimator_covariance_generator.write_matrix(Matrix(P_new_simple[1]), "B", False)
    yaw_estimator_covariance_generator.close()


def generate_code():
    print('Starting code generation:')
    print('Creating symbolic variables ...')

    dt = symbols("dt", real=True)  # dt

    # 系统白噪声
    epi_h,epi_v,epi_a,epi_ea = symbols("epi_h epi_v epi_a epi_ea", real=True);
    epi_noise = Matrix([epi_h,epi_v,epi_a,epi_ea])

    u = Matrix([epi_noise])
    # 上面这个矩阵是4x1

    # 控制输入对应的4个噪声
    # input noise
    epi_h_var, epi_v_var, epi_a_var,epi_ea_var = symbols("epi_h_var epi_v_var epi_a_var epi_ea_var", real=True)

    var_u = Matrix.diag(epi_h_var, epi_v_var, epi_a_var,epi_ea_var)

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

    # position in NED local frame (north, east, down)
    pz = symbols("pd", real=True)
    p = Matrix([pz])

    # state vector at arbitrary time t
    state = Matrix([p,v,a,ea])

    print('Defining state propagation ...')
    ea_new = p1*ea;
    a_new = k1*a;
    v_new = v + a * dt
    p_new = p + v * dt + 0.5*a*dt*dt;

    # predicted state vector at time t + dt
    state_new = Matrix([p_new, v_new, a_new, ea_new])

    print('Computing state propagation jacobian ...')
    A = state_new.jacobian(state)
    G = state_new.jacobian(u)

    P = create_symmetric_cov_matrix()

    print('Computing covariance propagation ...')
    P_new = A * P * A.T + G * var_u * G.T

    for index in range(4):
        for j in range(4):
            if index > j:
                P_new[index,j] = 0

    print('Simplifying covariance propagation ...')
    P_new_simple = cse(P_new, symbols("PS0:400"), optimizations='basic')

    print('Writing covariance propagation to file ...')
    cov_code_generator = CodeGenerator("./zzc/state_4_22.cpp")
    cov_code_generator.print_string("Equations for covariance matrix prediction, without process noise!")
    cov_code_generator.write_subexpressions(P_new_simple[0])
    cov_code_generator.write_matrix(Matrix(P_new_simple[1]), "nextP", True, "(", ")")

    cov_code_generator.close()

    print('Finished')

if __name__ == "__main__":
    # generate_code()
    yaw_estimator()
