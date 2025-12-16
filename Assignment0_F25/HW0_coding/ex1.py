import numpy as np

def dot_product(A, B):
    # TODO: Compute the dot product of matrices A and B
    result = np.dot(A, B) # Placeholder for the result. Write your answer here
    return result

def matrix_transpose(A):
    # TODO: Compute the transpose of matrix A
    result = A.T # Placeholder for the result. Write your answer here
    return result

def matrix_determinant(A):
    # TODO: Compute the determinant of matrix A
    result = np.linalg.det(A) # Placeholder for the result. Write your answer here
    return result

def matrix_inverse(A):
    # TODO: Compute the inverse of matrix A
    result = np.linalg.inv(A) # Placeholder for the result. Write your answer here
    return result

def matrix_rank(B):
    # TODO: Calculate the rank of matrix B
    result = np.linalg.matrix_rank(B) # Placeholder for the result. Write your answer here
    return result

def vector_norm(B):
    # TODO: Calculate the vector norm of B
    result = np.linalg.norm(B) # Placeholder for the result. Write your answer here
    return result

def multiply_matrix_vector(A, vector):
    # TODO: Multiply matrix A by a vector
    result = A @ vector # Placeholder for the result. Write your answer here
    return result

def main():
    # TODO: Define matrices A and B with appropriate values
    A = np.array([[1,0],[0,1]])  # Populate with appropriate values
    B = np.array([[1,2,3],[4,5,6]])  # Populate with appropriate values
    
    # Perform operations
    A_dot_B = dot_product(A, B)
    A_transpose = matrix_transpose(A)
    A_det = matrix_determinant(A)
    A_inv = matrix_inverse(A)
    B_rank = matrix_rank(B)
    
    # TODO: Define a vector with appropriate values
    vector = np.array([[1],[2]])  # Populate with appropriate values
    
    A_vector = multiply_matrix_vector(A, vector)
    vector_norm_result = vector_norm(A_vector)

    # Print results
    print("Dot product of A and B:", A_dot_B)
    print("Transpose of A:", A_transpose)
    print("Determinant of A:", A_det)
    print("Inverse of A:", A_inv)
    print("Rank of B:", B_rank)
    print("A multiplied by vector:", A_vector)
    print("Norm of A*vector:", vector_norm_result)

if __name__ == "__main__":
    main()