#!/usr/bin/env python3

from sympy import *
from code_gen import *

# q: quaternion describing rotation from frame 1 to frame 2
# returns a rotation matrix derived form q which describes the same
# rotation

# cov表示什么？是指协方差矩阵吗？
# 构造协方差矩阵
def create_cov_matrix(i, j):
    if j >= i:
        return Symbol("P(" + str(i) + "," + str(j) + ")", real=True)
        # legacy array format
        # return Symbol("P[" + str(i) + "][" + str(j) + "]", real=True)
    else:
        return 0

#  矩阵转置
def create_Tbs_matrix(i, j):
    return Symbol("Tbs(" + str(i) + "," + str(j) + ")", real=True)
    # legacy array format
    # return Symbol("Tbs[" + str(i) + "][" + str(j) + "]", real=True)

# 构造协对称的协方差矩阵？
def create_symmetric_cov_matrix():
    # define a symbolic covariance matrix
    P = Matrix(2,2,create_cov_matrix)

    for index in range(2):
        for j in range(2):
            if index > j:
                P[index,j] = P[j,index]

    return P


def generate_code():
    print('Starting code generation:')
    print('Creating symbolic variables ...')

    dt = symbols("dt", real=True)  # dt

    # 系统白噪声
    epi_v,epi_a = symbols("epi_v epi_a", real=True);
    epi_noise = Matrix([epi_v,epi_a])

    u = Matrix([epi_noise])
    # 上面这个矩阵是2x1

    # 控制输入对应的2个噪声
    # input noise
    epi_v_var, epi_a_var = symbols("epi_v_var epi_a_var", real=True)

    var_u = Matrix.diag(epi_v_var, epi_a_var)

    # define state vector
    k1_now = symbols("k1", real=True)
    k1 = Matrix([k1_now])

    accel = symbols("az", real=True)
    a = Matrix([accel])

    # velocity in NED local frame (north, east, down)
    vz = symbols("vd", real=True)
    v = Matrix([vz])

    # state vector at arbitrary time t
    state = Matrix([v,a])

    print('Defining state propagation ...')
    a_new = k1*a;
    v_new = v + a * dt

    # predicted state vector at time t + dt
    state_new = Matrix([v_new, a_new])

    print('Computing state propagation jacobian ...')
    A = state_new.jacobian(state)
    G = state_new.jacobian(u)

    P = create_symmetric_cov_matrix()

    print('Computing covariance propagation ...')
    P_new = A * P * A.T + G * var_u * G.T

    for index in range(2):
        for j in range(2):
            if index > j:
                P_new[index,j] = 0

    print('Simplifying covariance propagation ...')
    P_new_simple = cse(P_new, symbols("PS0:400"), optimizations='basic')

    print("Generate covariance matrix P");
    P_simple = cse(P, symbols("PS0:400"), optimizations='basic');

    print("Generate covariance matrix A");
    A_simple = cse(A, symbols("PS0:400"), optimizations='basic');

    print("Generate covariance matrix P");
    G_simple = cse(G, symbols("PS0:400"), optimizations='basic');

    print('Writing covariance propagation to file ...')
    cov_code_generator = CodeGenerator("./zzc/test2.cpp")
    cov_code_generator.print_string("Equations for covariance matrix prediction, without process noise!")
    cov_code_generator.write_subexpressions(P_new_simple[0])
    cov_code_generator.write_matrix(Matrix(P_new_simple[1]), "nextP", True, "(", ")")

    cov_code_generator.print_string("Writing original P matrix to file!")
    cov_code_generator.write_subexpressions(P_simple[0])
    cov_code_generator.write_matrix(Matrix(P_simple[1]), "P", True, "(", ")")

    cov_code_generator.print_string("Writing A matrix to file!")
    cov_code_generator.write_subexpressions(A_simple[0])
    cov_code_generator.write_matrix(Matrix(A_simple[1]), "A", True, "(", ")")

    cov_code_generator.print_string("Writing G matrix to file!")
    cov_code_generator.write_subexpressions(G_simple[0])
    cov_code_generator.write_matrix(Matrix(G_simple[1]), "G", True, "(", ")")

    cov_code_generator.close()

    print('Finished')


if __name__ == "__main__":
    generate_code()
