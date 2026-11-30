# Advanced Control Systems - Master's degree in Computer Engineering for Robotics and Smart Industry

>  Author: Enrico Bonoldi, University of Verona, A.Y. 2024/25

## Trajectory generation

The trajectory is generated in joint space by combining sinusoidal signals at different frequencies (multisine excitation) with randomly distributed Gaussian pulses:

$$
q_j(t) = q_{j,0} + \alpha \left[
\sum_{k=1}^{K} A_{j,k}\sin(\omega_{j,k}t+\phi_{j,k})
+
\sum_{l=1}^{L} B_{j,l}
\exp\left(-\frac{(t-c_{j,l})^2}{2\sigma_{j,l}^2}\right)
\right]
$$

where:

- $q_{j,0}$ is the nominal joint position;
- $A_{j,k}$, $\omega_{j,k}$ and $\phi_{j,k}$ are the sinusoidal amplitudes, frequencies and phases;
- $B_{j,l}$, $c_{j,l}$ and $\sigma_{j,l}$ are the Gaussian pulse amplitudes, centres and widths;
- $\alpha$ is a scaling factor used to satisfy the actuator effort limits.

Joint velocities and accelerations are obtained analytically by differentiating the position trajectory.

The trajectory has a duration of 10 seconds and a sampling time of 1 ms. The required joint efforts are computed using the robot inverse dynamics model, and the trajectory amplitude is scaled until all sampled efforts are within 80% of the actuator limits.

## Extracting the trajectory

The generated trajectory is stored in `sys_id_trajectory.mat` and can be loaded in MATLAB as follows:

```matlab
load("sys_id_trajectory.mat", "trajectory");

t   = trajectory.time;
q   = trajectory.q;
dq  = trajectory.qd;
ddq = trajectory.qdd;
tau = trajectory.effort;
```

Each signal is stored as a `3 x N` matrix, where each row corresponds to a joint and each column to a time sample. The time vector has dimensions `1 x N`.

The joint quantities are expressed in SI units (rad, m, Nm, N).

## Generating a different trajectory

To generate an independent trajectory, change the random seed at the beginning of the generation script:

```matlab
seed = 123;
rng(seed, 'twister');
```

Different seeds produce different excitation profiles while maintaining the same trajectory structure and sampled effort constraints. Joint position and velocity limits should be verified separately.
