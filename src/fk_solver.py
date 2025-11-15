import numpy as np
pi=np.pi
# ----------------------------
# 1. Element-wise (Hadamard)
# ----------------------------
def deg2rad(deg):
    """
    Convert degrees to radians.
    Formula: rad = deg * π / 180
    """
    return deg * np.pi / 180.0

def hadamard(A, B):
    """Element-wise multiplication: C[i,j] = A[i,j] * B[i,j]"""
    return A * B   # or np.multiply(A, B)

# ----------------------------
# 2. Matrix multiplication
# ----------------------------
def matmul(A, B):
    """Matrix multiplication: C[i,j] = Σ_k A[i,k] * B[k,j]"""
    return A @ B   # or np.matmul(A, B)

# ----------------------------
# 3. Dot product (vectors)
# ----------------------------
def dot(u, v):
    """Dot product of two vectors: Σ_i u[i] * v[i]"""
    return np.dot(u, v)

# ----------------------------
# 4. Outer product (vectors)
# ----------------------------
def outer(u, v):
    """Outer product: C[i,j] = u[i] * v[j]"""
    return np.outer(u, v)

# ----------------------------
# 5. Tensor dot (generalized contraction)
# ----------------------------
def tensordot(A, B, axes=1):
    """Generalized contraction over specified axes"""
    return np.tensordot(A, B, axes=axes)


# ----------------------------
# Example usage
# ----------------------------

# Rotation matrix (2D)
def rot2d(theta):
    """
    2D rotation matrix for angle theta (radians).
    [[cosθ, -sinθ],
     [sinθ,  cosθ]]
    """
    return np.array([
        [np.cos(theta), -np.sin(theta)],
        [np.sin(theta),  np.cos(theta)]
    ])
def pos(theta):
    """
    2D rotation matrix for angle theta (radians).
    [[cosθ, -sinθ],
     [sinθ,  cosθ]]
    """
    return np.array([
        [np.cos(theta)],
        [np.sin(theta)]
    ])


# Matrix multiplication
def matmul(A, B):
    """
    Matrix multiplication: C = A @ B
    """
    return A @ B
flip = np.array([[0, 1],
                  [1, 0]])

base=np.array([[0],[0.14]])
def coor(t1,t2,z,y):
    l1=.353553
    l2=(.22**2+.055**2)**.5
    print("l2",l2)
    t1+=deg2rad(8.13)
    #print("t1",t1)
    print("t1",t1,"t2",t2)
    p1=matmul(flip,pos(t1))*l1
    rot=matmul(flip,rot2d(pi/2+t1))
    rot2=rot2d(-t1-t2)
    pos3=np.array([[z],[y]])
    print(pos3,"pos3")
    p3=matmul(rot2,pos3)
    pos2=pos(t2-0.22299)*l2
    p2=matmul(rot,pos2)
    print(rot)
    print(p1,"\np2",p2,"\n coor",p1+p2+p3+base)
    coordinates=p1+p2+p3+base
    return coordinates

