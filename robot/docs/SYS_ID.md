# Dynamic parameter identification

`parameter_estimation.m` estimates the robot's inertial parameters from the
signals saved by `trajectory_gen.m`. It fits the initial part of the trajectory
and reconstructs joint efforts over the final two seconds to validate the fit.

## Data and model

Run the scripts from this directory:

```matlab
trajectory_gen
parameter_estimation
```

The generator loads `robot_model.mat`, creates a multisine trajectory with smooth
random pulses, and scales its amplitude to meet sampled effort limits. It saves
`sys_id_trajectory.mat` with these fields:

| Field | Size | Meaning |
| --- | --- | --- |
| `trajectory.time` | `1 x Ns` | Sample times |
| `trajectory.q` | `3 x Ns` | Joint positions |
| `trajectory.qd` | `3 x Ns` | Analytical velocities |
| `trajectory.qdd` | `3 x Ns` | Analytical accelerations |
| `trajectory.effort` | `3 x Ns` | Efforts evaluated using `myRobot.func.tau` |

Each signal column corresponds to one time sample. For the RPR robot, effort
units are `[Nm; N; Nm]`.

The estimator copies the loaded robot, keeping its geometry, centres of mass,
joint definitions, and gravity fixed. For each moving link it replaces the mass
and six independent inertia entries with symbolic parameters:

$$
\theta_i = [m_i, I_{xx,i}, I_{yy,i}, I_{zz,i}, I_{yz,i}, I_{xz,i}, I_{xy,i}]^T.
$$

The inertia entries parameterize the symmetric matrix stored in `myRobot.MoI`
in that link's local frame. The script estimates these entries directly;
converting them into centre-of-mass inertias would be a separate calculation.
MATLAB's `params(:)` stacks the seven parameters of each link consecutively,
giving 21 unknowns for three links.

## The symbolic Jacobian trick

The inverse dynamics are

$$
\tau(q,\dot q,\ddot q;\theta)
= B(q;\theta)\ddot q + C(q,\dot q;\theta)\dot q + G(q;\theta).
$$

With geometry and centres of mass fixed, these equations are linear in the
masses and inertia entries. `B` is a sum of terms proportional to those
parameters; the joint-position derivatives used to construct `C` preserve that
linearity, and `G` is linear in mass. Therefore,

$$
\tau(q,\dot q,\ddot q;\theta) = Y(q,\dot q,\ddot q)\theta.
$$

Differentiating efforts with respect to the **parameter vector** extracts their
coefficients automatically:

$$
Y_{ij} = \frac{\partial\tau_i}{\partial\theta_j},
\qquad Y = \operatorname{jacobian}(\tau,\theta).
$$

For example, if a scalar effort is

$$
\tau = m\bigl(a\ddot q + g\cos q\bigr) + I\ddot q,
$$

its parameter Jacobian is simply

$$
\frac{\partial\tau}{\partial[m,I]}
= [a\ddot q + g\cos q,\;\ddot q].
$$

This is an exact coefficient extraction for the chosen linear parameterization.
In the script, the symbolic dynamics are rebuilt after replacing the parameters,
then compiled into a numerical regressor function:

```matlab
state = myRobot.jointsSymbol;  % Columns: q, qd, qdd.
tau = mySymbolicRobot.dynamics.B*state(:,3) ...
    + mySymbolicRobot.dynamics.C*state(:,2) + mySymbolicRobot.dynamics.G;
Yfunc = matlabFunction(jacobian(tau, params), 'Vars', {state(:)});
```

`Yfunc` accepts the nine-element column `[q; qd; qdd]` and returns a `3 x 21`
matrix. Symbolic differentiation happens once; evaluating all trajectory samples
uses the resulting numerical function.

The identity can be checked symbolically with
`simplify(tau - jacobian(tau, params)*params)`, which should return zero for this
model. If a model includes a known parameter-independent effort term `b`, use
`tau - b = Y*theta`. If additional unknowns introduce products such as `m*l^2`,
choose suitable lumped parameters before applying this method.

## Stacking samples and fitting

For each sample `k`, the script evaluates `Yk` using the saved positions,
velocities, and accelerations. Stacking samples gives

$$
\mathcal{Y} = \begin{bmatrix}Y_1\\Y_2\\\vdots\\Y_N\end{bmatrix},
\qquad
u = \begin{bmatrix}\tau_1\\\tau_2\\\vdots\\\tau_N\end{bmatrix}.
$$

Every sample contributes three consecutive rows, one per joint. This matches
MATLAB's column-wise `reshape(trajectory.effort(:,train), [], 1)`.
`repelem(train, n)` selects the corresponding regressor rows.

The fit uses only the training samples:

```matlab
Y_train = Y_eval(repelem(train, n),:);
estimatedParams = pinv(Y_train) * reshape(trajectory.effort(:,train), [], 1);
```

This solves the least-squares problem

$$
\hat\theta = \mathcal{Y}_{\mathrm{train}}^+u_{\mathrm{train}}
= \underset{\theta}{\arg\min}\,
\|\mathcal{Y}_{\mathrm{train}}\theta-u_{\mathrm{train}}\|_2^2,
$$

with `pinv` choosing the minimum-norm solution when several parameter vectors
fit equally well. Some inertial parameters appear only through combinations or
have no effect on this robot's motion. The printed regressor rank indicates how
many independent parameter directions the training data identify. Accurate
effort reconstruction can therefore coexist with nonunique individual masses
and inertias. The fit imposes no positivity or physical-consistency constraints.

## Validation and effort recreation

The split is chronological and controlled by `validationSeconds = 2`:

```matlab
train = ts < ts(end) - validationSeconds;
validation = ~train;
```

For the current 10-second trajectory, sampled every millisecond, training uses
8,000 samples from `0` through `7.999 s`; validation uses 2,001 samples from
`8` through `10 s`. Validation efforts never enter the parameter fit.

The fitted parameters are held fixed while the script reconstructs efforts
from the saved validation states:

$$
\hat\tau_k = Y(q_k,\dot q_k,\ddot q_k)\hat\theta,
\qquad e_k = \tau_k-\hat\tau_k.
$$

The script plots generated and recreated efforts, plots their differences, and
reports each joint's root mean square error:

$$
\operatorname{RMSE}_j
= \sqrt{\frac{1}{N_{\mathrm{val}}}\sum_{k\in\mathrm{val}}e_{j,k}^2}.
$$

Here recreation means evaluating inverse dynamics along the saved motion; joint
trajectories are supplied as inputs. Since the data are noise-free and generated
by the same robot model, this validation checks the identification procedure on
unseen samples of that trajectory. It does not establish accuracy on hardware
or account for measurement noise and unmodelled dynamics.

The estimator requires MATLAB with Symbolic Math Toolbox.
