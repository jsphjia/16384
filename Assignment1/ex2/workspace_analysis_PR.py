import numpy as np
import matplotlib.pyplot as plt

def endEffector_PR(d, theta, l1):
    s1 = np.sin(theta)
    c1 = np.cos(theta)

    x = l1 * c1
    y = l1 * s1 + d
    return y, x

def workspace_analysis_PR(linkLengths):
    nSamples = 50
    minAngle = 0
    maxAngle = 2 * np.pi
    minD = 0

    theta = np.linspace(minAngle, maxAngle, nSamples)
    d_f = np.linspace(minD, linkLengths[0], nSamples)
    x = np.zeros(nSamples**2)
    y = np.zeros(nSamples**2)

    for i in range(nSamples):
        for j in range(nSamples):
            index = i * nSamples + j
            y[index], x[index] = endEffector_PR(d_f[j], theta[i], linkLengths[1])

    plt.figure()
    plt.plot(x, y, 'o')
    plt.title('End Effector Workspace')
    plt.xlabel('x [m]')
    plt.ylabel('y [m]')
    plt.axis('equal')
    plt.axis('tight')
    plt.show()

# Example usage
linkLengths = [1,1]
workspace_analysis_PR(linkLengths)