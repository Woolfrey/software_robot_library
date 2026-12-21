/**
 * @file    MinimumArcLength.cpp
 * @author  Jon Woolfrey
 * @email   jonathan.woolfrey@gmail.com
 * @date    July 2025
 * @version 1.0.0
 * @brief   Source code for the minimum arc length class.
 *
 * @details This is used for creating curves over a 2D plane with a short path length. Internally
 *          it is parameterised in polar coordinates. The angle parameter follows a quintic polynomial
 *          in time, whereas the radius parameter is a hyperbolic sine of the angle. It is suitable
 *          for short paths for differential drive robots subject to non-holonomic constraints.
 *
 *          NOTE: r'' = r is the Euler-Lagrange equation of int (r^2 + r'^2) dphi, not of the arc
 *          length int sqrt(r^2 + r'^2) dphi. By Cauchy-Schwarz L^2 <= theta * int (r^2 + r'^2) dphi,
 *          so this minimises an upper bound on the squared arc length.
 *
 * @copyright (c) 2025 Jon Woolfrey
 *
 * @license   OSCL - Free for non-commercial open-source use only.
 *            Commercial use requires a license.
 *
 * @see https://github.com/Woolfrey/software_robot_library for more information.
 */

#include <cmath>
#include <stdexcept>
#include <string>
#include <Trajectory/MinimumArcLength.h>

namespace RobotLibrary { namespace Trajectory {

  ////////////////////////////////////////////////////////////////////////////////////////////////////
 //                                       Constructor                                              //
////////////////////////////////////////////////////////////////////////////////////////////////////
MinimumArcLength::MinimumArcLength(const RobotLibrary::Model::Pose2D &startPose,
 		                           const Eigen::Vector2d &endPoint,
 		                           const double &startTime,
 		                           const double &endTime,
 		                           const Eigen::Vector2d &startVelocity)
: _initialPose(startPose)
{
	if (startTime == endTime)
	{
		throw std::invalid_argument("[ERROR] [TRAJECTORY GENERATOR] Constructor: "
					                "Start time was equal to end time (" + std::to_string(startTime) + " = "
					                + std::to_string(endTime) + "). You cannot move in zero time!");
	}
	else if (startTime > endTime)
	{
		throw std::invalid_argument("[ERROR] [TRAJECTORY GENERATOR] Constructor: "
		                            "Start time was greater than end time (" + std::to_string(startTime) + " > "
		                            + std::to_string(endTime) + "). You cannot go back in time!");
	}

	Eigen::Vector2d localEndPoint = _initialPose.inverse() * endPoint;                              // Transform to local coordinate frame

	double r = localEndPoint.norm();                                                                // i.e. the final radius of the curve

	double theta = std::atan2(localEndPoint[1], localEndPoint[0]);                                  // Get the angle for the polar coordinates

    RobotLibrary::Math::FunctionPoint startValues, endValues;
    startValues.value            = 0.0;                                                             // Always start from zero, in either case
    startValues.secondDerivative = 0.0;                                                             // Acceleration at start is zero
    endValues.firstDerivative    = 0.0;                                                             // Velocity at end is zero
    endValues.secondDerivative   = 0.0;                                                             // Acceleration at end is zero

    double finalLocalHeading;                                                                       // We need to compute this conditionally

    // Generate the trajectory based on whether we follow curve or straight line
    if (std::fabs(theta) < 1e-03)
    {
        _straightLine               = true;
        startValues.firstDerivative = startVelocity[0];
        endValues.value             = r;                                                            // Use the radius parameter
        finalLocalHeading           = 0.0;
    }
    else                                                                                            // Form curved path
    {
        _straightLine   = false;
        endValues.value = theta;                                                                    // Use the angle parameter

        _directionChange = (theta > 0) ? 1 : -1;

        // NOTE: r(\theta) = c_1 * e^{\theta} + c_2 * e^{-\theta},
        //       but since r_1 = 0.0 and \theta_1 = 0.0 we have c_2 = -c_1, i.e. r = 2 c_1 sinh(\theta).
        _c1 = r / (2 * std::sinh(theta));                                                           // Takes the sign of theta
        _c2 = -_c1;

        // NOTE: At phi = 0, ds/dphi = 2|c_1|, so v = |omega| * 2|c_1|. Dividing by 2*c_1 (not |c_1|)
        //       gives omega the sign of theta. The initial curvature is fixed by the geometry
        //       at 1/|c_1|, so startVelocity[1] cannot be matched and is ignored.
        startValues.firstDerivative = startVelocity[0] / (2 * _c1);

        double dr = _c1 * std::exp(theta) - _c2 * std::exp(-theta);
        double dx =  dr * std::cos(theta) - r * std::sin(theta);
        double dy =  dr * std::sin(theta) + r * std::cos(theta);

        finalLocalHeading = std::atan2(dy * _directionChange, dx * _directionChange);               // Here theta is a substitute for omega so we get the correct sign
    }

    // NOTE: For the quintic with p(0) = 0, p(1) = 1, p'(1) = p''(0) = p''(1) = 0, and a = p'(0) (normalised),
    //       dp/dtau = (1 - tau)^2 * (a + 2*a*tau + (30 - 15*a)*tau^2), which is monotonic iff 0 <= a <= 2.5.
    //       Outside this range the angle parameter overshoots and the robot reverses.
    double normalisedRate = startValues.firstDerivative * (endTime - startTime) / endValues.value;

    if (normalisedRate < 0.0 or normalisedRate > 2.5)
    {
        throw std::invalid_argument("[ERROR] [TRAJECTORY GENERATOR] Constructor: "
                                    "Initial speed is incompatible with the duration and distance "
                                    "(normalised rate = " + std::to_string(normalisedRate) + ", must be in [0, 2.5]). "
                                    "The trajectory would overshoot or reverse.");
    }

     _polynomial = RobotLibrary::Math::Polynomial(startValues, endValues, startTime, endTime, 5);   // Create quintic polynomial

     // Resize values now for the state
     _state.position.resize(3);                                                                     // Save as x, y, \psi
     _state.velocity.resize(2);                                                                     // Save as v, \omega
     _state.acceleration.resize(2);                                                                 // Save as a, \alpha

     // We need to save values in the underlying base class
     _startTime = startTime;
     _endTime   = endTime;

     _startPoint.position     = Eigen::Vector3d(startPose.translation()[0], startPose.translation()[1], startPose.angle());
     _startPoint.velocity     = startVelocity;
     _startPoint.acceleration = Eigen::Vector2d::Zero();

     _endPoint.position     = Eigen::Vector3d(endPoint[0], endPoint[1], startPose.angle() + finalLocalHeading);
     _endPoint.velocity     = Eigen::Vector2d::Zero();
     _endPoint.acceleration = Eigen::Vector2d::Zero();
}

  ////////////////////////////////////////////////////////////////////////////////////////////////////
 //                               Get the state for the given time                                 //
////////////////////////////////////////////////////////////////////////////////////////////////////
RobotLibrary::Trajectory::State
MinimumArcLength::query_state(const double &time)
{
         if (time <= _startTime) return _startPoint;
    else if (time >  _endTime)   return _endPoint;
    else
    {
        // NOTE: The trajectory is specified in the initial coordinate frame of the robot;
        //       we need to transform it.
        double localHeading;
        Eigen::Vector2d localPosition;

        RobotLibrary::Math::FunctionPoint point = _polynomial.evaluate_point(time);

        if (_straightLine)
        {
            localPosition[0] = point.value;                                                         // x-coordinate
            localPosition[1] = 0;                                                                   // y-coordinate

            localHeading = 0.0;

            _state.velocity[0] = point.firstDerivative;                                             // Linear velocity = dr/dt
            _state.velocity[1] = 0.0;                                                               // No turning

            _state.acceleration[0] = point.secondDerivative;                                        // Linear acceleration
            _state.acceleration[1] = 0.0;                                                           // No turning
        }
        else
        {
            double theta = point.value;                                                             // Polar angle phi
            double omega = point.firstDerivative;                                                   // dphi/dt (NOT the yaw rate)
            double alpha = point.secondDerivative;                                                  // d^2 phi/dt^2

            double r   = _c1 * std::exp(theta) + _c2 * std::exp(-theta);
            double dr  = _c1 * std::exp(theta) - _c2 * std::exp(-theta);

            localPosition[0] = r * std::cos(theta);                                                 // x-coordinate
            localPosition[1] = r * std::sin(theta);                                                 // y-coordinate

            double dx = dr * std::cos(theta) - r * std::sin(theta);
            double dy = dr * std::sin(theta) + r * std::cos(theta);

            localHeading = std::atan2(dy * _directionChange, dx * _directionChange);                // Angular velocity could be zero, so here we use the direction change as a substitute

            double ds = std::sqrt(r * r + dr * dr);                                                 // Partial derivative of arc length w.r.t. angle parameter

            // NOTE: dpsi/dphi = (r^2 + 2r'^2 - r r'')/(r^2 + r'^2) = 1 + sech(2 phi) since r'' = r.
            double headingRate      = 1.0 + 1.0 / std::cosh(2.0 * theta);                           // dpsi/dphi
            double headingRateSlope = -2.0 * std::tanh(2.0 * theta) / std::cosh(2.0 * theta);       // d^2 psi/dphi^2

            _state.velocity[0] = std::fabs(omega) * ds;                                             // Linear velocity = ds/dt = |dphi/dt| * ds/dphi
            _state.velocity[1] = omega * headingRate;                                               // Yaw rate

            // NOTE: d(ds/dphi)/dphi = (r r' + r' r'')/ds = 2 r r'/ds. Since phi is monotonic,
            //       sign(omega) = _directionChange.
            _state.acceleration[0] = _directionChange * (alpha * ds + (2.0 * r * dr * omega * omega) / ds); // Linear acceleration
            _state.acceleration[1] = alpha * headingRate + omega * omega * headingRateSlope;        // Yaw acceleration
        }

        _state.position.head(2) = _initialPose * localPosition;                                     // Point transformation
        _state.position[2]      = _initialPose.angle() + localHeading;                              // Convert to global coordinate frame

        return _state;
    }
}

} } // namespace
