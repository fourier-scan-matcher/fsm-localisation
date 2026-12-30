# Copyright 2026 Alexandros Filotheou
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
Shared arithmetic for the node level tests of the published covariances.

A ROS covariance is a 6 by 6 array over x, y, z, roll, pitch and yaw, laid
out row by row. The node estimates only the block over x, y and yaw, so these
helpers read that block out as a 3 by 3 matrix, carry it the way the matcher
composes poses, and compare two such matrices.
"""

import math

from rcl_interfaces.srv import GetParameters
import rclpy

COVARIANCE_SIZE = 6
PLANAR_AXES = (0, 1, 5)
NANOSECONDS_PER_SECOND = 1000000000

ROUNDING_TOLERANCE = 1e-9


def planar_block(covariance):
    """Return the x, y and yaw block of a 6 by 6 covariance, as rows."""
    return [[covariance[row * COVARIANCE_SIZE + column]
             for column in PLANAR_AXES]
            for row in PLANAR_AXES]


def planar_indices():
    """Return the indices of the x, y and yaw block in a 6 by 6 array."""
    return [row * COVARIANCE_SIZE + column
            for row in PLANAR_AXES for column in PLANAR_AXES]


def outside_planar_block(covariance):
    """Return every entry of a 6 by 6 covariance outside x, y and yaw."""
    inside = set(planar_indices())
    return [value for index, value in enumerate(covariance)
            if index not in inside]


def as_covariance(block):
    """Return a 6 by 6 covariance holding block over x, y and yaw."""
    covariance = [0.0] * (COVARIANCE_SIZE * COVARIANCE_SIZE)
    for index, value in zip(planar_indices(),
                            [value for row in block for value in row]):
        covariance[index] = value
    return covariance


def product(a, b):
    """Return the matrix product of two 3 by 3 matrices."""
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def transposed(a):
    """Return the transpose of a 3 by 3 matrix."""
    return [[a[j][i] for j in range(3)] for i in range(3)]


def sandwiched(jacobian, block):
    """Return jacobian times block times the transpose of jacobian."""
    return product(product(jacobian, block), transposed(jacobian))


def added(a, b):
    """Return the sum of two 3 by 3 matrices."""
    return [[a[i][j] + b[i][j] for j in range(3)] for i in range(3)]


def subtracted(a, b):
    """Return a less b, for two 3 by 3 matrices."""
    return [[a[i][j] - b[i][j] for j in range(3)] for i in range(3)]


def determinant(a):
    """Return the determinant of a 3 by 3 matrix."""
    return (a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]))


def principal_minors(a):
    """
    Return every principal minor of a 3 by 3 matrix, with its order.

    A symmetric matrix has no negative direction exactly when none of these
    is negative.
    """
    minors = [(1, a[i][i]) for i in range(3)]
    for i, j in ((0, 1), (0, 2), (1, 2)):
        minors.append((2, a[i][i] * a[j][j] - a[i][j] * a[j][i]))
    minors.append((3, determinant(a)))
    return minors


def carried_from_base(block, base, pose):
    """
    Return the covariance of a base pose carried to a pose composed onto it.

    The Jacobian of the composition with respect to the base depends on the
    two positions alone.
    """
    jacobian = [[1.0, 0.0, -(pose[1] - base[1])],
                [0.0, 1.0, pose[0] - base[0]],
                [0.0, 0.0, 1.0]]
    return sandwiched(jacobian, block)


def turned(block, heading):
    """Return a covariance turned from a frame at heading into its parent."""
    rotation = [[math.cos(heading), -math.sin(heading), 0.0],
                [math.sin(heading), math.cos(heading), 0.0],
                [0.0, 0.0, 1.0]]
    return sandwiched(rotation, block)


def size_of(block):
    """Return the largest diagonal entry, the scale a tolerance is set by."""
    return max(abs(block[i][i]) for i in range(3))


def blocks_agree(a, b):
    """Return whether two 3 by 3 matrices agree up to rounding."""
    tolerance = ROUNDING_TOLERANCE * max(size_of(a), size_of(b))
    return all(abs(a[i][j] - b[i][j]) <= tolerance
               for i in range(3) for j in range(3))


def negative_minors(block):
    """
    Return the principal minors of a symmetric matrix that are negative.

    A minor counts as negative only below rounding, which for a minor of
    order k scales with the matrix's size to the power k.
    """
    scale = size_of(block)
    return [(order, minor) for order, minor in principal_minors(block)
            if minor < -ROUNDING_TOLERANCE * scale ** order]


def interval_between(earlier, later):
    """Return the seconds from one header stamp to another, as sec, nanosec."""
    nanoseconds = ((later[0] - earlier[0]) * NANOSECONDS_PER_SECOND
                   + later[1] - earlier[1])
    return nanoseconds / NANOSECONDS_PER_SECOND


def stamp_of(message):
    """Return the header stamp of a message as sec, nanosec."""
    return (message.header.stamp.sec, message.header.stamp.nanosec)


def parameter_values(node, node_name, names, timeout):
    """Return the values the named node holds for names, in their order."""
    client = node.create_client(GetParameters,
                                '/%s/get_parameters' % node_name)
    assert client.wait_for_service(timeout_sec=timeout), \
        'the parameter service of %s never appeared' % node_name

    request = GetParameters.Request()
    request.names = list(names)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    assert future.result() is not None, \
        'the parameter service of %s did not respond' % node_name
    return future.result().values
