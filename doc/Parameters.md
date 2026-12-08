## Parameters

Description of the node parameters and how to tune them.

**This document is work-in-progress.**

## Likelihood calculation

- **match\_dist\_min** (float, default: `0.2`, unit: meter):\
    Point to map distance larger than *match\_dist\_min* is ignored in the likelihood calculation.
- **match\_dist\_flat** (float, default: `0.05`, unit: meter):\
    Point-to-map distance smaller than *match\_dist\_flat* is clipped to *match\_dist\_flat*. Set to three-sigma of the input pointcloud noise or larger to avoid fixing to local minimums.

## Expansion resetting

- **match\_ratio\_thresh** (float, default: `0.0`, unit: ratio):\
    Trigger the expansion resetting if the ratio of the measured points which have corresponding map points is smaller than *match\_ratio\_thresh*. Set 0.0 to disable the expansion resetting.
- **expansion\_var\_(x|y|z)** (float, default: `0.2`, unit: meter):\
    Gaussian noise distribution to expand the particle distribution on the expansion resetting.
- **expansion\_var\_(roll|pitch|yaw)** (float, default: `0.05`, unit: radian):\
    Gaussian noise distribution to expand the particle distribution on the expansion resetting.

## Motion prediction

- **odom\_err\_lin\_lin** (float, default: `0.1`, unit: meter/meter):\
    Standard deviation of the translational error per unit of the translational component of the robot's motion.
- **odom\_err\_lin\_ang** (float, default: `0.05`, unit: radian/meter):\
    Standard deviation of the rotational error per unit of the translational component of the robot's motion.
- **odom\_err\_ang\_lin** (float, default: `0.05`, unit: meter/radian):\
    Standard deviation of the translational error per unit of the rotational component of the robot's motion.
- **odom\_err\_ang\_ang** (float, default: `0.05`, unit: radian/rad):\
    Standard deviation of the rotational error per unit of the rotational component of the robot's motion.
- **odom\_err\_integ\_lin\_tc** (float, default: `10.0`, unit: second):\
    Time constant to forget the integral of the translational odometry error.
- **odom\_err\_integ\_lin\_sigma** (float, default: `100.0`, unit: meter):\
    Acceptable range of the integral of the translational odometry error.
- **odom\_err\_integ\_ang\_tc** (float, default: `10.0`, unit: second):\
    Time constant to forget the integral of the rotational odometry error.
- **odom\_err\_integ\_ang\_sigma** (float, default: `100.0`, unit: radian):\
    Acceptable range of the integral of the rotational odometry error.

## ROS communication

- **odom\_queue\_size** (int, default: `200`, unit: count):\
    Odometry subscriber queue size
- **imu\_queue\_size** (int, default: `200`, unit: count):\
    IMU subscriber queue size
- **cloud\_queue\_size** (int, default: `100`, unit: count):\
    Point cloud subscriber queue size

## Failure detection

- **use\_mrf\_failure\_detector** (bool, default: `false`):\
    Estimate and publish the failure probability. The parameters below are read only when this is set.
- **mrf\_failure\_detector/clip\_(near|far)** (float, default: `0.5`, `10.0`, unit: meter):\
    Horizontal range of the points to use, in the robot frame.
- **mrf\_failure\_detector/clip\_z\_(min|max)** (float, default: `-2.0`, `2.0`, unit: meter):\
    Height range of the points to use, in the robot frame. Points on the floor fit the map at any horizontal error, so leaving them out makes a horizontal misalignment stand out.
- **mrf\_failure\_detector/max\_residual\_error** (float, default: `1.0`, unit: meter):\
    Points with no map point this close are not used. The closest map point is searched with *dist\_weight\_(x|y|z)* applied, and the residual is the distance to it in meters.
- **mrf\_failure\_detector/max\_residual\_errors\_num** (int, default: `200`, unit: count):\
    Number of points, sampled at random, to use per measurement. The inference costs the square of this.
- **mrf\_failure\_detector/min\_valid\_residual\_errors\_num** (int, default: `10`, unit: count):\
    With this many points or fewer, the failure probability is not estimated and published as a negative value.
- **mrf\_failure\_detector/normal\_distribution\_(mean|var)** (float, default: `0.0`, `0.04`, unit: meter, meter^2):\
    Residual distribution of aligned points. Set the variance to the spread of the residuals of aligned points: with the default, a residual close to zero is about as likely misaligned as aligned, and a few far points can then make the whole scan misaligned.
- **mrf\_failure\_detector/exponential\_distribution\_lambda** (float, default: `4.0`, unit: 1/meter):\
    Residual distribution of misaligned points.
- **mrf\_failure\_detector/transition\_probability\_matrix** (float array, default: `[0.8, 0.0, 0.2, 0.0, 0.8, 0.2, 0.333, 0.333, 0.333]`):\
    Row-major 3x3 matrix of how the class of one point bears on the class of another, in the order aligned, misaligned, unknown.
- **mrf\_failure\_detector/max\_lpb\_computation\_num** (int, default: `1000`, unit: count):\
    Maximum number of message passing steps after the first pass over all pairs.
- **mrf\_failure\_detector/sampling\_num** (int, default: `1000`, unit: count):\
    Number of class assignments sampled to estimate the failure probability.
- **mrf\_failure\_detector/misalignment\_ratio\_threshold** (float, default: `0.1`, unit: ratio):\
    A sampled assignment is a failure if the ratio of misaligned points to aligned and misaligned points is this or more,
- **mrf\_failure\_detector/unknown\_ratio\_threshold** (float, default: `0.7`, unit: ratio):\
    or if the ratio of unknown points to all the points is this or more.
- **mrf\_failure\_detector/coupling\_strength** (float, default: `-1.0`):\
    How strongly the class of each point is drawn to those of the others: each point takes the geometric mean of the messages of the others raised to this power.
    `0` classifies the points one by one, and a negative value lets every point take the message of every other one, as als_ros does.
    The expected ratios in `vector.y` and `vector.z` of `failure_probability` are graded around `3` to `10`.

The defaults are those of als_ros, which is for 2D LiDARs. On ROS 2, the parameter names use `.` in place of `/`.
