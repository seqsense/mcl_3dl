## Algorithms

A fundamental algorithm of *mcl_3dl* node is Monte Carlo localization (MCL), aka particle filter localization.
MCL represents a probabilistic distribution of estimated pose as density and weight of particles and estimates the pose from the distribution.

### Measurement

#### LIDAR measurement model

In general, *beam_range_finder_model* can reduce false positive matching of the measured point in the map, but is heavier than *likelihood_field_range_finder_model*.
(These models are well-described in the book Probabilistic Robotics, by Thrun, Burgard, and Fox.)

*mcl_3dl* node uses both *beam_range_finder_model* and *likelihood_field_range_finder_model* to perform good matching result with light computation power.
The node calculates a likelihood of each particle by multiplying a likelihood of *likelihood_field_range_finder_model*, by using a larger number of randomly sampled points, and a likelihood of *beam_range_finder_model*, by using only a few randomly sampled points.
It realizes pointcloud matching with small computation power with rejecting matched-but-wrong matches.

In this implementation, the likelihood of *likelihood_field_range_finder_model* is a summation of distances from each measured point to closest point in the map. 
The closest point search uses a grid of cells holding the map points, and the measured point is voxel filtered and random sampled to reduce computation power.

Likelihood of *beam_range_finder_model* is calculated by ray casting.
Where `N` is the number of rays of measured point, `n` is the number of the rays which passes through objects described in the map, and *alpha* is a rejection weight, the likelihood is given as `alpha^(n/N)`.

#### Axis dependent distance weight

In some environments like a floor with a sparse wall, e.g., temporary scaffolds with guard rails, distance in Z-direction must be less cared, since the number of points which can fix estimated Z position is relatively large.
In *mcl_3dl* node, the weight coefficient of distance calculation is changed by parameters.
For example in a scaffold based plant, `(dist_weight_x, dist_weight_y, dist_weight_z)=(1.0, 1.0, 5.0)` seems reasonable.

#### Acceleration measurement model

A likelihood of the vehicle posture is calculated by taking a difference between the acceleration vector in IMU data and particle pose.

### Prediction

The pose of the particles is predicted according to odometry data with noise parameters.
Using odometry data compensated by IMU is recommended.

### Resampling

*mcl_3dl* node resamples particles by copying particles which have large probability according to the distribution.
Copied particles are spread by the Gaussian noise.

### Expansion resetting

*mcl_3dl* has an ad-hoc implementation of the expansion resetting method.
(More theoretical method and its implementation were proposed in [[Ueda 2004]](https://ieeexplore.ieee.org/document/1389781/).)

The node spreads particle distribution by given Gaussian noise if the ratio of the measured points which have corresponding map points is smaller than the threshold.
By using the expansion resetting, the particle distribution can recover the true pose even if there are local minimum solutions, as shown on the right side of the figure below.
![left: without expansion resetting, right: with expansion resetting](images/expansion_resetting.gif)

### Failure detection

With `use_mrf_failure_detector`, *mcl_3dl* tells how likely the estimated pose is to be wrong and publishes it as `failure_probability` (`geometry_msgs/Vector3Stamped`, the probability in `vector.x`, negative when there were too few points to tell).
`vector.y` and `vector.z` carry the expected ratios of misaligned points to aligned and misaligned points and of unknown points to all the points used, negative in the same case.
It implements the misalignment recognition of N. Akai et al., "Misalignment Recognition Using Markov Random Fields With Fully Connected Latent Variables for Detecting Localization Failures," IEEE RA-L 4(4), 2019, following its reference implementation in [als_ros](https://github.com/NaokiAkai/als_ros).

Once per measurement, points of the scan are placed at the estimated pose, and each gets a residual: the distance to the closest map point.
Each point is either aligned, misaligned, or unknown (not in the map, such as a person), and each class has its own residual distribution: a normal distribution folded at zero, an exponential distribution, and a uniform distribution.
The classes of all the points are estimated together on a Markov random field in which every point is connected to every other, so the classes are decided on the whole scan rather than point by point.
The failure probability is the share of class assignments, sampled from the estimated classes, in which too many points are misaligned or unknown.
As every point takes the message of every other one, the classes of nearly all the points end up the same, and the failure probability is close to either 0 or 1.
With `mrf_failure_detector/coupling_strength`, each point takes the messages of the others only as much as those of that many average points, and the expected ratios grow with the share of points that do not fit the map.
Points that fit the map at a wrong pose leave residuals of the order of the error and raise the misaligned ratio, while points on things that are not in the map leave larger residuals and raise the unknown ratio.

The points of each class are published as `~/mrf_aligned`, `~/mrf_misaligned` and `~/mrf_unknown` while subscribed.
