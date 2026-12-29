/**
 * Formic VIO estimator input
 *
 * Where formic_vio_est takes the VIO pose from.
 *
 * @group Formic VIO Estimator
 * @value 0 formic_odom (the Jetson bridge)
 * @value 1 vehicle_visual_odometry (Gazebo, simulation only)
 * @reboot_required true
 */
PARAM_DEFINE_INT32(FORMIC_VIO_SRC, 0);

/**
 * Formic VIO estimator largest pose delay
 *
 * A pose older than this when it arrives is dropped. Also the shortest IMU history kept.
 *
 * @group Formic VIO Estimator
 * @unit ms
 * @min 50
 * @max 600
 */
PARAM_DEFINE_INT32(FORMIC_VIO_DLY, 400);

/**
 * Formic VIO estimator timeout
 *
 * The VIO counts as stale, and the instance as unhealthy, when the newest pose used is older than
 * this. Position mode then fails over to Altitude mode.
 *
 * @group Formic VIO Estimator
 * @unit s
 * @min 0.1
 * @max 2.0
 * @decimal 2
 */
PARAM_DEFINE_FLOAT(FORMIC_VIO_TOUT, 0.3f);

/**
 * Formic VIO estimator attitude time constant
 *
 * How fast the output is pulled toward each VIO attitude.
 *
 * @group Formic VIO Estimator
 * @unit s
 * @min 0.02
 * @max 2.0
 * @decimal 2
 */
PARAM_DEFINE_FLOAT(FORMIC_VIO_TAU_A, 0.1f);

/**
 * Formic VIO estimator velocity time constant
 *
 * How fast the output is pulled toward each VIO velocity.
 *
 * @group Formic VIO Estimator
 * @unit s
 * @min 0.02
 * @max 2.0
 * @decimal 2
 */
PARAM_DEFINE_FLOAT(FORMIC_VIO_TAU_V, 0.25f);

/**
 * Formic VIO estimator position time constant
 *
 * How fast the output is pulled toward each VIO position.
 *
 * @group Formic VIO Estimator
 * @unit s
 * @min 0.02
 * @max 2.0
 * @decimal 2
 */
PARAM_DEFINE_FLOAT(FORMIC_VIO_TAU_P, 0.25f);

/**
 * Formic VIO estimator height above ground from the VIO
 *
 * Off: the height above ground of this instance is the copy of EKF2's.
 * On: this instance fills it from formic_vio_agl, the height above ground level (AGL) of the VIO.
 * Land mode, the slowdown near the ground and terrain hold then read it while the VIO flies.
 *
 * @group Formic VIO Estimator
 * @boolean
 */
PARAM_DEFINE_INT32(FORMIC_AGL_USE, 0);

/**
 * Formic VIO estimator largest sigma of the ground level
 *
 * An AGL message with a larger standard deviation of the ground level is not used.
 *
 * @group Formic VIO Estimator
 * @unit m
 * @min 0.01
 * @max 2.0
 * @decimal 2
 */
PARAM_DEFINE_FLOAT(FORMIC_AGL_SIG, 0.3f);

/**
 * Formic VIO estimator hold time of the ground level
 *
 * The ground level is kept for this time after the newest AGL message that was used. After it
 * the height above ground is not valid.
 *
 * @group Formic VIO Estimator
 * @unit s
 * @min 0.0
 * @max 10.0
 * @decimal 1
 */
PARAM_DEFINE_FLOAT(FORMIC_AGL_HOLD, 2.0f);
