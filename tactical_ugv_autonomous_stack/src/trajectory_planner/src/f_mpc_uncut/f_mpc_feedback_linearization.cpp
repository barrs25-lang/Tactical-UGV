// Simulation environment for the DARPA Tactical Mapping Project
// Author: Julius Allen Marshall
// Date Created: December 6th, 2021
// Last Modified: March 16th, 2022
// Contact: mjulius@vt.edu

// File Decscription ####################################################################################
// This source file implements the UGV's feedback-linearization layer: it maps the flat/virtual control
// inputs (lambda) produced by the MPC solver onto the physical longitudinal force F_x and front steering
// angle delta_f the planar bicycle-model vehicle actually needs, per the exact non-linear tire-slip
// derivation in ugv_feedback_linearization_state_space.md. F_x and delta_f are algebraic functions of
// the predicted state chi and virtual control lambda at each horizon step, so unlike the quadrotor's
// thrust chain, no auxiliary integration/rotational-kinematics machinery is required.
// End File Decscription ################################################################################

#include <f_mpc_uncut.h>
#include <f_mpc_globals.h>

// Member function of F_MPC_UNCUT object
// get_Ginv_pos_k: computes the inverse decoupling matrix G_pos^{-1}(psi) (Sec. 3 of
// ugv_feedback_linearization_state_space.md) that maps target inertial accelerations minus drift
// onto the physical control inputs [F_x, delta_f]^T.
// INPUTS: float representing the heading angle psi, pointer to a matrix representing G_inv (2x2)
// OUTPUTS: none (this function modifies values pointed at by the last argument)
void F_MPC_UNCUT::get_Ginv_pos_k(float psi, Eigen::MatrixXf* G_inv)
{

	float mass = quadrotor.mass;
	float Pcf = quadrotor.cornering_stiffness_front;

	float ci = cos(psi);
	float si = sin(psi);

	(*G_inv)(0,0) = mass*ci;
	(*G_inv)(0,1) = mass*si;

	(*G_inv)(1,0) = -(mass*si) / (2.0*Pcf);
	(*G_inv)(1,1) = (mass*ci) / (2.0*Pcf);

	// cout << "<FMPC> get_Ginv_pos_k complete" << endl;

} // void F_MPC_UNCUT::get_Ginv_pos_k(float psi, Eigen::MatrixXf* G_inv)


// Member function of F_MPC_UNCUT object
// get_f_pos_k: computes the non-linear drift vector f_pos(chi, psi, dpsi) (Sec. 3 of
// ugv_feedback_linearization_state_space.md), using the full arctan tire sideslip formulation with
// numerical regularization near zero longitudinal velocity.
// INPUTS: floats representing the heading angle psi, yaw rate dpsi, and body-frame velocities vx, vy,
// pointer to a matrix representing f (2x1)
// OUTPUTS: none (this function modifies values pointed at by the last argument)
void F_MPC_UNCUT::get_f_pos_k(float psi, float dpsi, float vx, float vy, Eigen::MatrixXf* f)
{

	float mass = quadrotor.mass;
	float a = quadrotor.dist_cg_to_front_axle;
	float b = quadrotor.dist_cg_to_rear_axle;
	float Pcf = quadrotor.cornering_stiffness_front;
	float Pcr = quadrotor.cornering_stiffness_rear;

	float vx_reg = max(vx, quadrotor.vx_regularization_eps);
	float theta_vf = atan((vy + a*dpsi) / vx_reg);
	float theta_vr = atan((vy - b*dpsi) / vx_reg);

	// Body-frame accelerations
	float ax_B = vy*dpsi;
	float ay_B = -(2.0*Pcf*theta_vf + 2.0*Pcr*theta_vr)/mass - vx*dpsi;

	float ci = cos(psi);
	float si = sin(psi);

	// Rotate the body-frame drift acceleration into the inertial frame: f_pos = R(psi) [ax_B; ay_B]
	(*f)(0,0) = ci*ax_B - si*ay_B;
	(*f)(1,0) = si*ax_B + ci*ay_B;

	// cout << "<FMPC> get_f_pos_k complete" << endl;

} // void F_MPC_UNCUT::get_f_pos_k(float psi, float dpsi, float vx, float vy, Eigen::MatrixXf* f)


// Member function of F_MPC_UNCUT object
// compute_force_steering_for_lambda_k_and_g_barrier: computes the physical control inputs
// [F_x, delta_f]^T and the g_barrier for a given virtual control policy lambda, using the exact
// non-linear feedback-linearized bicycle-model control law of Sec. 5 of
// ugv_feedback_linearization_state_space.md.
// INPUTS: pointer to a matrix storing the predicted state trajectory chi = [x, y, xdot, ydot]^T (4 x T),
// pointer to a matrix storing the virtual control policy lambda = [lambda_x, lambda_y]^T (2 x T)
// OUTPUTS: boolean indicating whether or not any element of g_barrier is <= 0
bool F_MPC_UNCUT::compute_force_steering_for_lambda_k_and_g_barrier(Eigen::MatrixXf* chi, Eigen::MatrixXf* lambda)
{

	// Define eigen matrices to store various values necessary for computing F_x, delta_f, and g_barrier
	Eigen::MatrixXf G_inv_k = Eigen::MatrixXf::Zero(2,2);
	Eigen::MatrixXf f_pos_k = Eigen::MatrixXf::Zero(2,1);
	Eigen::MatrixXf accel_target_k = Eigen::MatrixXf::Zero(2,mpc_params.T);

	// Yaw rate is still treated as a measured/exogenous quantity in f_pos(.). Heading psi, however,
	// is propagated along the horizon from the planned velocity (see below) instead of being frozen
	// at the measured pose[14]: a non-holonomic vehicle's heading follows its velocity, so holding
	// psi fixed while the holonomic chi-plan moves sideways made the tire model see that lateral
	// motion as sideslip and demand ~2*atan(vy/vx_reg) of steering, saturating delta_f.
	float psi = pose[14];
	float dpsi = pose[17];

	// Below this planned speed (m/s) the velocity direction is too noisy to define a heading, so the
	// previous horizon step's heading (initially the measured one) is carried forward.
	const float psi_from_velocity_min_speed = 0.05;

	// Wheelbase: the heading can only change as fast as a kinematic bicycle allows,
	// |dpsi/dt| <= |v|*tan(delta_f_max)/L. Snapping psi straight onto the planned velocity direction
	// (e.g. -0.34 -> -1.04 rad in one 0.1s step) made the control law demand steering far past lock.
	const float wheelbase = quadrotor.dist_cg_to_front_axle + quadrotor.dist_cg_to_rear_axle;

	// The rate-limiter and the resulting steering use steer_margin*delta_f_max, not delta_f_max itself:
	// with the full limit, a saturated heading change gives delta = atan(tan(delta_f_max)*|v|/vx) >=
	// delta_f_max (vx <= |v|), so every plan whose initial direction was more than ~4.7 deg off the
	// heading (from rest) was rejected by g_barrier at delta = 0.50003 > 0.50.
	const float steer_margin = 0.95f;
	const float delta_lim = steer_margin*quadrotor.delta_f_max;

	// Iterate over the number of time steps
	for (unsigned short int i = 0; i < mpc_params.T; i++)
	{

		// Target linear accelerations. eig_A/eig_B are the DISCRETE-time double-integrator matrices,
		// so eig_A*chi + eig_B*lambda is the next-step state (its velocity rows are next-step
		// velocities, not accelerations). For the double integrator the virtual control lambda is
		// itself the inertial acceleration [xddot, yddot].
		accel_target_k(0,i) = (*lambda)(0,i); // xddot_lin
		accel_target_k(1,i) = (*lambda)(1,i); // yddot_lin

		float xdot = (*chi)(2,i);
		float ydot = (*chi)(3,i);

		// Predicted heading at this horizon step: align with the planned velocity. If that velocity
		// points behind the current heading estimate, the vehicle is reversing, so keep the body
		// axis and flip the direction (vx < 0) rather than spinning the heading by pi.
		const float psi_prev = psi;
		bool heading_rate_saturated = false;
		if (sqrt(xdot*xdot + ydot*ydot) > psi_from_velocity_min_speed)
		{
			float psi_vel = atan2(ydot, xdot);
			if (cos(psi_vel - psi) < 0.0)
			{
				psi_vel = atan2(-ydot, -xdot);
			}
			const float dpsi_max = sqrt(xdot*xdot + ydot*ydot)*tan(delta_lim)/wheelbase*mpc_params.delta_t;
			const float dpsi_des = atan2(sin(psi_vel - psi), cos(psi_vel - psi));
			heading_rate_saturated = fabs(dpsi_des) > dpsi_max;
			psi += max(-dpsi_max, min(dpsi_des, dpsi_max));
		}

		// Body-frame velocity components (Sec. 2): [vx; vy] = R^{-1}(psi) [xdot; ydot]
		float vx =  xdot*cos(psi) + ydot*sin(psi);
		float vy = -xdot*sin(psi) + ydot*cos(psi);

		// Get the decoupling matrix inverse G_pos^{-1}(psi) and the drift vector f_pos(.)
		get_Ginv_pos_k(psi,&G_inv_k);
		get_f_pos_k(psi,dpsi,vx,vy,&f_pos_k);

		// Solve the feedback-linearized control law: [F_x; delta_f] = G_pos^{-1}(psi) (accel_target - f_pos)
		u_k.col(i) = G_inv_k*(accel_target_k.col(i) - f_pos_k);

		// Low speed: the tire-slip model (placeholder cornering stiffness, vx regularized to
		// vx_regularization_eps) turns any lateral velocity into huge slip-compensation steering
		// (~1 rad). Below ~1 m/s use the kinematic bicycle instead, delta = atan(L*dpsi/dt / vx),
		// with the rate-limited heading change of this step; blend over 0.7..1.0 m/s.
		{
			const float dpsi_step = atan2(sin(psi - psi_prev), cos(psi - psi_prev));
			const float vx_den = (vx >= 0.0f ? 1.0f : -1.0f) * max(fabs(vx), 0.05f);
			float delta_kin = atan(wheelbase*(dpsi_step/mpc_params.delta_t)/vx_den);
			// A saturated heading change is, by construction, a turn at steering lock (delta_lim)
			if (heading_rate_saturated)
			{
				delta_kin = (delta_kin >= 0.0f ? 1.0f : -1.0f)*delta_lim;
			}
			delta_kin = max(-delta_lim, min(delta_kin, delta_lim));
			const float w_dyn = max(0.0f, min(1.0f, (fabs(vx) - 0.7f)/0.3f));
			u_k(1,i) = w_dyn*u_k(1,i) + (1.0f - w_dyn)*delta_kin;
		}

		// Repurpose the previously-unused v_k member (already sized 2 x T, never written to
		// anywhere else in the codebase) to carry the genuine physical [vx; delta_f] pair per
		// horizon step, since F_x (Newtons) is not an actuatable input on this vehicle -- only
		// steering and a speed command are.
		v_k(0,i) = vx;        // body-frame forward speed, m/s
		v_k(1,i) = u_k(1,i);  // delta_f, rad

		// Check each bound separately: the product of the two factors is also positive when BOTH
		// are violated (e.g. Fx=-175 N with delta_f=-0.82 rad was accepted and published).
		const float fx_factor = quadrotor.Fx_max*quadrotor.Fx_max - u_k(0,i)*u_k(0,i);
		const float df_factor = quadrotor.delta_f_max*quadrotor.delta_f_max - u_k(1,i)*u_k(1,i);
		g_barrier(i,0) = fx_factor * df_factor;

		if (fx_factor <= 0 || df_factor <= 0)
		{
			// Diagnostic: which factor (Fx or delta_f) actually exceeded its bound, and by how
			// much, plus the inputs that produced it -- to find the exact values driving the
			// "Plan #N failed at 1 segment" pattern without needing live stdout access.
			{
				std::string diagMsg = "G_BARRIER_DIAG step=" + to_string(i)
					+ " Fx=" + to_string(u_k(0,i)) + " Fx_max=" + to_string(quadrotor.Fx_max)
					+ " delta_f=" + to_string(u_k(1,i)) + " delta_f_max=" + to_string(quadrotor.delta_f_max)
					+ " accel_target=(" + to_string(accel_target_k(0,i)) + "," + to_string(accel_target_k(1,i)) + ")"
					+ " f_pos=(" + to_string(f_pos_k(0,0)) + "," + to_string(f_pos_k(1,0)) + ")"
					+ " psi=" + to_string(psi) + " dpsi=" + to_string(dpsi)
					+ " vx=" + to_string(xdot*cos(psi) + ydot*sin(psi))
					+ " vy=" + to_string(-xdot*sin(psi) + ydot*cos(psi));
				cout << diagMsg << endl;
				log_f_mpc.writeToLog(diagMsg);
			}

			g_barrier = Eigen::MatrixXf::Ones(mpc_params.T,1);
			return true;
		}

	} // for (unsigned short int i = 0; i < mpc_params.T; i++)

	lambda_k = accel_target_k;

	cout << "<FMPC> compute_force_steering_for_lambda_k_and_g_barrier complete" << endl;

	return false;

} // bool F_MPC_UNCUT::compute_force_steering_for_lambda_k_and_g_barrier(Eigen::MatrixXf* chi, Eigen::MatrixXf* lambda)
