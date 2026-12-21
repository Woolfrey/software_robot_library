/**
 * @file    HermiteTrajectory.cpp
 * @author  Jon Woolfrey
 * @email   jonathan.woolfrey@gmail.com
 * @date    March 2026
 * @version 1.0.0
 * @brief   Source files for the HermiteTrajectory class.
 *
 * @details This class uses a Hermite spline to generate a trajectory for a mobile robot whose
 *          kinematics is described by a unicycle model. Its configuration is SE(2), and its control
 *          space is linear velocity (m/s) and angular velocity (rad/s).
 *
 *          The path is a pair of quintic Hermite splines x(s), y(s) over a normalised parameter
 *          s in [0, 1] (NOT arc length). The end tangents are scaled by the chord length d so the
 *          path shape is independent of the distance travelled. The parameter s(t) follows a
 *          quintic in time.
 *
 * @copyright (c) 2026 Jon Woolfrey
 *
 * @license   OSCL - Free for non-commercial open-source use only.
 *            Commercial use requires a license.
 *
 * @see https://github.com/Woolfrey/software_robot_library for more information.
 */

#include <cmath>
#include <stdexcept>
#include <string>
#include <Trajectory/HermiteTrajectory.h>

namespace RobotLibrary { namespace Trajectory {

  ////////////////////////////////////////////////////////////////////////////////////////////////////
 //                                         Constructor                                            //
////////////////////////////////////////////////////////////////////////////////////////////////////
HermiteTrajectory::HermiteTrajectory(const RobotLibrary::Model::Pose2D &startPose,
                                     const RobotLibrary::Model::Pose2D &endPose,
                                     const double &startTime,
                                     const double &endTime,
                                     const Eigen::Vector3d &startTwist)
: _startPose(startPose),
  _endPose(endPose),
  _startTime(startTime),
  _endTime(endTime),
  _startTwist(startTwist)
{
    // Ensure inputs are logical
    if (startTime >= endTime)
    {
        throw std::invalid_argument("[ERROR] [UNICYCLE TRAJECTORY] Constructor: "
                                    "Start time " + std::to_string(startTime) + " >= "
                                    "end time " + std::to_string (endTime) + ".");
    }

    using namespace RobotLibrary::Math;                                                             // For brevity
    using namespace RobotLibrary::Trajectory;

    double chordLength = (endPose.translation() - startPose.translation()).norm();                  // Scales the tangents of the spline

    if (chordLength < 1e-06)
    {
        throw std::invalid_argument("[ERROR] [UNICYCLE TRAJECTORY] Constructor: "
                                    "Start and end positions are coincident; a path cannot be formed.");
    }

    double angle    = startPose.angle();
    double velocity = startTwist[0] * std::cos(angle) + startTwist[1] * std::sin(angle);           // Project world-frame twist on to heading

    // A path cannot represent turning on the spot, so ignore curvature at very low speed
    double curvature = (std::fabs(velocity) > 1e-06) ? startTwist[2] / velocity : 0.0;

    // NOTE: With r(s) = r(sigma), sigma = d*s, we have r' = d*t and r'' = d^2 * kappa * n,
    //       where t is the unit tangent and n is the unit normal.

    // Set up the x-position spline
    FunctionPoint xStart;
    xStart.value            = startPose.translation()[0];
    xStart.firstDerivative  = chordLength * std::cos(angle);
    xStart.secondDerivative = - curvature * chordLength * chordLength * std::sin(angle);

    FunctionPoint xEnd;
    xEnd.value            = endPose.translation()[0];
    xEnd.firstDerivative  = chordLength * std::cos(endPose.angle());
    xEnd.secondDerivative = 0.0;                                                                    // Zero curvature at the end

    _xSpline = Polynomial(xStart, xEnd, 0.0, 1.0, 5);                                               // Quintic polynomial

    // Set up the y-position spline
    FunctionPoint yStart;
    yStart.value            = startPose.translation()[1];
    yStart.firstDerivative  = chordLength * std::sin(angle);
    yStart.secondDerivative = curvature * chordLength * chordLength * std::cos(angle);

    FunctionPoint yEnd;
    yEnd.value            = endPose.translation()[1];
    yEnd.firstDerivative  = chordLength * std::sin(endPose.angle());
    yEnd.secondDerivative = 0.0;                                                                    // Zero curvature at the end

    _ySpline = Polynomial(yStart, yEnd, 0.0, 1.0, 5);                                               // Quintic polynomial

    // Set up the path parameter trajectory s(t)
    double initialRate = velocity / chordLength;                                                    // v = |r'| * sdot = d * sdot at s = 0

    // NOTE: For the quintic with s(0) = 0, s(1) = 1, s'(1) = s''(0) = s''(1) = 0, and a = sdot(0)*T,
    //       ds/dtau = (1 - tau)^2 * (a + 2*a*tau + (30 - 15*a)*tau^2), which is monotonic iff 0 <= a <= 2.5.
    //       Outside this range s(t) leaves [0, 1] and the robot overshoots or reverses.
    double normalisedRate = initialRate * (endTime - startTime);

    if (normalisedRate > 2.5)
    {
        throw std::invalid_argument("[ERROR] [UNICYCLE TRAJECTORY] Constructor: "
                                    "Initial speed is too high for the duration and distance "
                                    "(v*T/d = " + std::to_string(normalisedRate) + " > 2.5). "
                                    "The trajectory would overshoot the end pose.");
    }

    FunctionPoint arcParameterStart;
    arcParameterStart.value            = 0.0;
    arcParameterStart.firstDerivative  = initialRate;
    arcParameterStart.secondDerivative = 0.0;

    FunctionPoint arcParameterEnd;
    arcParameterEnd.value            = 1.0;
    arcParameterEnd.firstDerivative  = 0.0;
    arcParameterEnd.secondDerivative = 0.0;

    _arcParameterTrajectory = Polynomial(arcParameterStart, arcParameterEnd, startTime, endTime, 5); // Quintic polynomial in time
}

  ////////////////////////////////////////////////////////////////////////////////////////////////////
 //                               Get the desired state for the given time                         //
////////////////////////////////////////////////////////////////////////////////////////////////////
RobotLibrary::Trajectory::PlanarState
HermiteTrajectory::query_state(const double &time)
{
    using namespace RobotLibrary::Model;
    using namespace RobotLibrary::Trajectory;
    using namespace Eigen;

    PlanarState desiredState;                                                                       // Value to be returned

    if (time <= _startTime)
    {
        desiredState.pose         = _startPose;
        desiredState.twist        = _startTwist;
        desiredState.acceleration = {0.0, 0.0, 0.0};
    }
    else if (time > _endTime)
    {

        desiredState.pose         = _endPose;
        desiredState.twist        = {0.0, 0.0, 0.0};                                                // Assume zero velocity at the end
        desiredState.acceleration = {0.0, 0.0, 0.0};
    }
    else
    {
        const auto &[s, sdot, sddot] = _arcParameterTrajectory.evaluate_point(time);                // Path parameter as a function of time
        const auto &[x, dx, ddx]     = _xSpline.evaluate_point(s);                                  // x-coordinate as a function of path parameter
        const auto &[y, dy, ddy]     = _ySpline.evaluate_point(s);                                  // y-coordinate as a function of path parameter

        // Third derivative w.r.t. s. The second derivative of a quintic is a cubic, so this
        // 4-point one-sided stencil is exact (up to round-off), and stays inside s in [0, 1].
        // Replace with an analytic derivative if Polynomial exposes one.
        auto third_derivative = [&s](RobotLibrary::Math::Polynomial &spline) -> double
        {
            const double h = (s < 0.5) ? 1e-03 : -1e-03;

            double f0 = spline.evaluate_point(s        ).secondDerivative;
            double f1 = spline.evaluate_point(s +     h).secondDerivative;
            double f2 = spline.evaluate_point(s + 2 * h).secondDerivative;
            double f3 = spline.evaluate_point(s + 3 * h).secondDerivative;

            return (-11.0 * f0 + 18.0 * f1 - 9.0 * f2 + 2.0 * f3) / (6.0 * h);
        };

        double dddx = third_derivative(_xSpline);
        double dddy = third_derivative(_ySpline);

        double angle = std::atan2(dy, dx);                                                          // i.e heading angle

        double numerator   = dx * ddy - dy * ddx;                                                   // N = x'y'' - y'x''
        double denominator = dx * dx + dy * dy + 1e-12;                                             // D = x'^2 + y'^2

        double dNumerator   = dx * dddy - dy * dddx;                                                // dN/ds
        double dDenominator = 2.0 * (dx * ddx + dy * ddy);                                          // dD/ds

        double angularVelocity     = sdot * numerator / denominator;                                // dpsi/dt

        double angularAcceleration = sddot * numerator / denominator
                                   + sdot * sdot * (dNumerator * denominator - numerator * dDenominator)
                                   / (denominator * denominator);

        desiredState.pose = Pose2D(x, y, angle);

        desiredState.twist = {dx * sdot,
                              dy * sdot,
                              angularVelocity};

        desiredState.acceleration = {dx * sddot + ddx * sdot * sdot,
                                     dy * sddot + ddy * sdot * sdot,
                                     angularAcceleration};
    }

    return desiredState;
}

} } // namespace
